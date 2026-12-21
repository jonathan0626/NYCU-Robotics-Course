"use strict";

// A shared orthographic projection for the offline explorer and README figure.
// The scene consumes MATLAB frame origins and rotations, never a second IK model.
globalThis.armScene = (() => {
  const data = globalThis.motionData;
  const colors = {joint: "#2063ce", cartesian: "#c96613"};
  const ink = "#16304c", faint = "#d5dfeb", red = "#bf344f";
  const last = data.time.length - 1;
  const firstFault = data.cartesian.valid.indexOf(false);
  const deg = Math.PI / 180;
  const n = value => Number(value.toFixed(2));

  function project(yaw, pitch) {
    const ca = Math.cos(yaw * deg), sa = Math.sin(yaw * deg);
    const cb = Math.cos(pitch * deg), sb = Math.sin(pitch * deg);
    function rotate([x, y, z]) {
      return [ca*x-sa*y, -(sa*x+ca*y)*sb-z*cb];
    }
    const points = [[0,0,0], ...data.targets];
    for (const mode of ["joint","cartesian"]) {
      points.push(...data[mode].xyz, ...data[mode].shoulder);
    }
    const flat = points.map(rotate);
    const bounds = [0,1].map(i => {
      const values = flat.map(p => p[i]);
      return [Math.min(...values), Math.max(...values)];
    });
    const scale = Math.min(9.5, 506/(bounds[0][1]-bounds[0][0]), 340/(bounds[1][1]-bounds[1][0]));
    return point => rotate(point).map((v,i) =>
      n([320,224][i] + scale*(v - (bounds[i][0]+bounds[i][1])/2)));
  }

  function line(a,b,color,width,attrs="") {
    return `<path d="M${a}L${b}" fill="none" stroke="${color}" stroke-width="${width}" stroke-linecap="round" ${attrs}/>`;
  }

  function circle([x,y],r,color,stroke="none",width=0) {
    return `<circle cx="${x}" cy="${y}" r="${r}" fill="${color}" stroke="${stroke}" stroke-width="${width}"/>`;
  }

  function polyline(points,color,width,attrs="") {
    return `<polyline points="${points.join(" ")}" fill="none" stroke="${color}" stroke-width="${width}" stroke-linejoin="round" stroke-linecap="round" ${attrs}/>`;
  }

  function background(p, selected) {
    let grid = "";
    for (let k = -50; k <= 50; k += 5) {
      grid += line(p([k,-30,-18]),p([k,60,-18]),faint,0.85);
      grid += line(p([-50,k+10,-18]),p([50,k+10,-18]),faint,0.85);
    }
    let html = `<g opacity=".72">${grid}</g>`;
    for (const [x,y,z] of data.targets) {
      html += line(p([x,y,z]),p([x,y,-18]),"#a1b3cb",1.4,'stroke-dasharray="3 5"');
      html += circle(p([x,y,-18]),3,"#98aac0");
    }
    for (const key of ["cartesian","joint"]) {
      const points = data[key].xyz.filter((_,i) => i%4 === 0 || i === last).map(p);
      const dashed = key === "cartesian" ? 'stroke-dasharray="7 5"' : "";
      html += polyline(points, colors[key], key === selected || !selected ? 3.3 : 2.3, dashed);
    }
    return html;
  }

  function labels(p) {
    return data.targets.map((target,i) => {
      const position = p(target);
      const [x,y] = position;
      const offset = i === 2 ? -25 : 25;
      const center = [x+offset, y-12];
      return line(position,center,ink,1.5) + circle(position,4.5,"white",ink,2) +
        circle(center,12.5,"white",ink,1.6) +
        `<text x="${center[0]}" y="${center[1]+5.2}" fill="${ink}" text-anchor="middle" font-size="15" font-weight="700">${"ABC"[i]}</text>`;
    }).join("");
  }

  // At a computed event the slider index is only a visual anchor. Both poses
  // were solved at the event time, which differs from the nearest sample.
  function poseAt(mode, i, event) {
    if (event) return event.mode === mode ? event : event.other;
    const track = data[mode];
    return {q:track.q[i], xyz:track.xyz[i], shoulder:track.shoulder[i], axes:track.axes[i]};
  }

  function robot(p, mode, i, event) {
    const {xyz:tip, shoulder:elbow, axes, rank} = poseAt(mode,i,event);
    const base = p([0,0,0]), joint = p(elbow), wrist = p(tip);
    const accent = rank === 5 ? "#7444bd" : (event || data[mode].valid[i] ? colors[mode] : red);
    let html = line(base,joint,ink,21) + line(base,joint,"#516783",11);
    const sleeve = p(elbow.map((v,j) => v + 0.46*(tip[j]-v)));
    html += line(joint,wrist,ink,13) + line(joint,wrist,"#bacadc",7);
    html += line(joint,sleeve,ink,23) + line(joint,sleeve,accent,15);
    for (const point of [base,joint]) {
      html += circle(point,15,ink) + circle(point,9,"white") + circle(point,5,ink);
    }
    html += circle(wrist,12,"white",ink,3) + circle(wrist,7,accent);
    for (let k=0; k<3; ++k) {
      const end = p(tip.map((v,j) => v + 6*axes[3*k+j]));
      const color = ["#c13d57","#0d896c","#2563ce"][k];
      html += line(wrist,end,color,3) + circle(end,3,color);
    }
    return html;
  }

  function plot(width,height,selected) {
    const toX = i => n(width*i/last), toY = q => n(height*(130-q)/210);
    const limit = data.limits[4][1];
    const edge = firstFault < 0 ? width : toX(firstFault);
    let html = `<rect x="${edge}" y="0" width="${width-edge}" height="${height}" fill="#fff0f2" rx="4"/>`;
    for (const value of [0,limit]) {
      html += line([0,toY(value)],[width,toY(value)],value ? red : faint,1.25,
        value ? 'stroke-dasharray="6 5"' : "");
    }
    for (const key of ["cartesian","joint"]) {
      const xy = data[key].q.map((q,i) => [toX(i),toY(q[4])]).filter((_,i) => i%4 === 0 || i === last);
      html += polyline(xy, colors[key], selected === key || !selected ? 3.4 : 2.2);
    }
    if (firstFault >= 0) html += circle([edge,toY(data.cartesian.q[firstFault][4])],5,red,"white",2);
    return html;
  }
  return {colors, firstFault, last, project, background, poseAt, robot, labels, plot};
})();
