"use strict";
// Package the local viewer as a single file for offline review.
const fs = require("node:fs");
const path = require("node:path");
const root = path.join(__dirname,"..");
const load = file => fs.readFileSync(path.join(root,"viewer",file),"utf8");
const scripts = ["samples.js","scene.js","workbench.js","app.js"].map(file =>
  `<script>${load(file)}</script>`).join("\n");
const font = fs.readFileSync(path.join(root,"viewer","geist.ttf")).toString("base64");
const css = load("style.css").replace("geist.ttf","data:font/ttf;base64,"+font);
const html = load("index.html")
  .replace('<link rel="stylesheet" href="style.css">', () => `<style>${css}</style>`)
  .replace(/ *<script src="[^"]+" defer><\/script>\s*/g,"")
  .replace("</body>", () => `<script type="text/plain" id="font-license">${load("Geist-OFL.txt")}</script>\n${scripts}\n</body>`);
const folder = path.join(root,"build");
const site = path.join(folder,"pages");
fs.mkdirSync(site,{recursive:true});
if (!fs.lstatSync(site).isDirectory() || fs.readdirSync(site).some(name => {
  const file = fs.lstatSync(path.join(site,name));
  return name !== "index.html" || !file.isFile() || file.nlink !== 1;
})) throw new Error("Unexpected files in build/pages. Move them aside before packaging.");
fs.writeFileSync(path.join(folder,"stanford-arm.html"),html);
fs.writeFileSync(path.join(site,"index.html"),html);
