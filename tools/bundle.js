"use strict";
// Package the local viewer as a single file for offline review.
const fs = require("node:fs");
const path = require("node:path");
const root = path.join(__dirname,"..");
const load = file => fs.readFileSync(path.join(root,"viewer",file),"utf8");
const scripts = ["samples.js","scene.js","app.js"].map(file =>
  `<script>${load(file)}</script>`).join("\n");
const html = load("index.html")
  .replace('<link rel="stylesheet" href="style.css">', () => `<style>${load("style.css")}</style>`)
  .replace(/ *<script src="[^"]+" defer><\/script>\s*/g,"")
  .replace("</body>", () => scripts+"\n</body>");
const folder = path.join(root,"build");
fs.mkdirSync(folder,{recursive:true});
fs.writeFileSync(path.join(folder,"stanford-arm.html"),html);
