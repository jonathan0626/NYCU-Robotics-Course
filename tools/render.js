"use strict";
// Regenerate the README chart with Node.js. No browser or chart packages.
const fs = require("node:fs");
const path = require("node:path");
require("../viewer/samples.js");
require("../viewer/scene.js");
const data = globalThis.motionData, scene = globalThis.armScene;
const project = scene.project(34,24);
const index = 150, width = 480, height = 230;
const threshold = scene.firstFault >= 0 ? data.time[scene.firstFault].toFixed(3) + " s" : "None";
const rows = ["joint","cartesian"].map((mode,i) => {
  const y = 440 + i*44;
  const values = data[mode];
  const length = values.length.toFixed(2);
  const count = values.valid.filter(Boolean).length;
  return `<g transform="translate(0 ${y})">
    <path d="M636 0h28" stroke="${scene.colors[mode]}" stroke-width="4" ${i ? 'stroke-dasharray="8 4"' : ""}/>
    <text x="679" y="7" font-weight="600">${i ? "Cartesian" : "Joint space"}</text>
    <text x="935" text-anchor="end" y="7">${length} cm</text>
    <text x="1145" text-anchor="end" y="7" fill="${i ? "#b52948" : "#08745d"}">${count} / ${data.time.length}</text>
  </g>`;
}).join("");
const svg = `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 530" width="1200" height="530" role="img" aria-labelledby="title desc">
<title id="title">Stanford arm motion comparison</title>
<desc id="desc">Comparison of the tool paths and wrist angles. First out-of-range Cartesian sample at ${threshold}.</desc>
<defs><clipPath id="viewport"><rect width="574" height="528" rx="20"/></clipPath></defs>
<rect x="1" y="1" width="1198" height="528" rx="20" fill="#ffffff" stroke="#d6e1ee" stroke-width="2"/>
<g font-family="Segoe UI,DejaVu Sans,sans-serif" fill="#16304c" font-size="20">
  <g clip-path="url(#viewport)">
    <rect x="2" y="2" width="572" height="526" rx="18" fill="#f6f9fd"/>
    <g transform="translate(-28 68) scale(.99)">
      ${scene.background(project)}
      ${scene.robot(project,"joint",index)}
      ${scene.labels(project)}
    </g>
  </g>
  <text x="38" y="54" font-size="26" font-weight="700">Tool paths</text>
  <text x="38" y="86" font-size="17" fill="#526b84">Joint pose at ${data.time[index].toFixed(3)} s</text>
  <text x="630" y="54" font-size="26" font-weight="700">Wrist angle · θ₅</text>
  <text x="1146" y="54" font-size="17" fill="#b52948" text-anchor="end">First sample over 100° · ${threshold}</text>
  <g transform="translate(665 90)">
    ${scene.plot(width,height)}
    <g font-size="17" fill="#526b84" text-anchor="end">
      <text x="-12" y="39" fill="#b52948">100°</text>
      <text x="-12" y="148">0°</text>
      <text x="-12" y="214">−60°</text>
    </g>
    <g font-size="17" fill="#526b84" text-anchor="middle">
      <text x="0" y="258">0 s</text><text x="240" y="258">0.5 s</text><text x="480" y="258">1 s</text>
    </g>
  </g>
  <path d="M630 371H1146" stroke="#d4dfea"/>
  <g font-size="17" font-weight="500" fill="#526b84">
    <text x="636" y="406">Planner</text>
    <text x="935" y="406" text-anchor="end">Length</text>
    <text x="1145" y="406" text-anchor="end">In-range samples</text>
  </g>
  ${rows}
</g>
</svg>
`;

const folder = path.join(__dirname,"..","docs");
fs.mkdirSync(folder,{recursive:true});
fs.writeFileSync(path.join(folder,"trajectories.svg"),svg);

// Zoom in on the two grid points straddling each computed event. The
// extra coloured mark comes from MATLAB, independent of the samples.
const details = {
  wrist: ["Wrist alignment",4,0,"θ₅ = 0°"],
  extension: ["Zero extension",2,0,"d₃ = 0 cm"],
  limit: ["Cartesian limit",4,data.limits[4][1],"θ₅ = 100°"],
};
function eventPanel(event,i) {
  const [name,axis,threshold,label] = details[event.kind];
  const after = data.time.findIndex(t => t > event.time);
  const before = after-1, track = data[event.mode].q;
  const color = event.rank < 6 ? "#6942b8" : "#b44d11";
  const value = j => track[j][axis]-threshold;
  const scale = 54/Math.max(Math.abs(value(before)),Math.abs(value(after)));
  const y = j => (196-scale*value(j)).toFixed(2);
  const offset = (event.time-data.time[before])/(data.time[after]-data.time[before]);
  const x = (64+232*offset).toFixed(2);
  return `<g transform="translate(${20+400*i} 0)">
    <text x="24" y="48" font-weight="700" font-size="24">${name}</text>
    <text x="24" y="82" fill="${color}" font-size="22" font-weight="600">${event.time.toFixed(6)} s</text>
    <text x="336" y="82" fill="#526b84" text-anchor="end">Rank ${event.rank}/6</text>
    <rect x="24" y="110" width="312" height="164" fill="#f4f7fb" rx="12"/>
    <path d="M24 196H336" stroke="#9cb0c7" stroke-dasharray="6 5"/>
    <path d="M64 ${y(before)}L${x} 196L296 ${y(after)}" stroke="${color}" fill="none" stroke-width="3"/>
    <circle cx="64" cy="${y(before)}" r="6" fill="#17304d"/>
    <circle cx="296" cy="${y(after)}" r="6" fill="#17304d"/>
    <circle cx="${x}" cy="196" r="8" fill="${color}" stroke="white" stroke-width="2.5"/>
    <g font-size="17" text-anchor="middle" fill="#526b84">
      <text x="64" y="302">${data.time[before].toFixed(3)} s</text>
      <text x="296" y="302">${data.time[after].toFixed(3)} s</text>
      <text x="180" y="302" fill="${color}" font-weight="600">${label}</text>
    </g>
  </g>`;
}
const events = `<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="332" viewBox="0 0 1200 332" role="img" aria-labelledby="heading">
<title id="heading">Two singularities and one travel limit between adjacent MATLAB samples</title>
<rect x="1" y="1" width="1198" height="330" rx="18" stroke="#d6e1ee" stroke-width="2" fill="#fff"/>
<path d="M400 30V302M800 30V302" stroke="#d6e1ee"/>
<g font-family="Segoe UI,DejaVu Sans,sans-serif" font-size="18" fill="#16304c">
  ${data.events.map(eventPanel).join("\n")}
</g>
</svg>
`;
fs.writeFileSync(path.join(folder,"events.svg"),events);
