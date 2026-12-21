"use strict";
const el=id=>document.getElementById(id);
const canvas=document.querySelector("canvas"), ctx=canvas.getContext("2d");
const storageKey="rover.bench.v1", now=()=>new Date().toISOString();
let reports=[], active=null, pose=room.home, path=[], index=0, traveled=0, ready=false;
const names={outbound:"To inspection",checking:"Verifying arrival",capture:"Saving snapshot",returning:"Returning home",parking:"Verifying home"};
function paint() {
  ctx.fillStyle="#203236"; ctx.fillRect(0,0,900,600);
  ctx.lineWidth=1; ctx.strokeStyle="#33484b";
  for(let x=0;x<=900;x+=75) for(let y=0;y<=600;y+=75) ctx.strokeRect(x,y,75,75);
  ctx.strokeStyle="#77918c"; ctx.lineWidth=5;ctx.strokeRect(2,2,896,596);
  function route(points,color) {
    ctx.strokeStyle=color;ctx.lineWidth=6;ctx.beginPath();
    for(const p of points)ctx.lineTo(p.x*150,p.y*150);
    ctx.stroke();
  }
  ctx.setLineDash([12,10]);route(path,"#809c9b");ctx.setLineDash([]);
  route(path.slice(0,index+1),"#b5ec85");
  for(const [p,label] of [[room.home,"Home"],[room.inspection,"Inspection"]]) {
    ctx.fillStyle="#edf5ee"; ctx.beginPath();ctx.arc(p.x*150,p.y*150,11,0,tau);ctx.fill();
    ctx.font="600 26px system-ui";ctx.textAlign="center";ctx.fillText(label,p.x*150,p.y*150-50);
  }
  ctx.save();ctx.translate(150*pose.x,150*pose.y);ctx.rotate(pose.a);
  ctx.fillStyle="#a9ed7c30";ctx.beginPath();ctx.arc(0,0,36,0,tau);ctx.fill();
  ctx.fillStyle="#b5ec85";ctx.fillRect(-27,-15,54,30);ctx.fillStyle="#152429";
  ctx.beginPath();ctx.moveTo(20,0);ctx.lineTo(0,11);ctx.lineTo(0,-11);ctx.fill();ctx.restore();
  el("metrics").textContent="Studio 01   ·   "+traveled.toFixed(2)+" m traveled   ·   4× playback";
}
function buttons() {
  el("start").disabled=!!active||!ready;el("origin").disabled=!!active;
  for(const id of ["stop","block","lose"]) el(id).disabled=!active;
}
function showReports() {
  const list=el("history");list.replaceChildren();
  if(!reports.length) list.textContent="No runs yet.";
  for(const r of reports) {
    const row=document.createElement("section");
    const title=document.createElement("span");
    title.textContent=new Date(r.started).toLocaleTimeString()+" · "+(r.outcome||r.step).replaceAll("_"," ")+" · "+(r.elapsedMs/1000).toFixed(1)+" s";
    row.append(title);
    function link(label,href,ext){
      const a=document.createElement("a");a.href=href;a.textContent=label;a.download="sim-"+r.id+ext;row.append(a);
    }
    if(r.snapshot?.startsWith("data:image/png;base64,"))link("Map snapshot",r.snapshot,".png");
    link("Report","data:application/json;charset=utf-8,"+encodeURIComponent(JSON.stringify(r,null,2)),".json");
    list.append(row);
  }
}
function save() {
  if(active) active.report.elapsedMs=Math.round(performance.now()-active.began);
  localStorage.setItem(storageKey,JSON.stringify(reports));showReports();
}
function fault(e) {
  if(active) {
    const r=active.report;r.interruptedStep=r.step;r.outcome=r.step==="capture"?"capture_failed":"system_fault";r.ended=now();active=null;
    try{save()}catch{showReports()}
  }
  ready=false;buttons();el("phase").textContent="Stopped";
  el("error").textContent="Cannot continue. Check local storage and reload. "+e.message;
}
function finish(outcome) {
  if(!active)return;
  const r=active.report;
  r.ended=now();r.outcome=outcome;r.finalPose={...pose};r.distanceM=traveled;
  if(outcome!=="completed")r.interruptedStep=r.step;
  else r.completed.push(r.step);
  r.elapsedMs=Math.round(performance.now()-active.began);
  active=null;buttons();el("phase").textContent=outcome.replaceAll("_"," ");
  try{save()}catch(e){fault(e)}
}
function enter(step) {
  const r=active.report;
  if(r.step)r.completed.push(r.step);
  r.step=step;active.changed=performance.now();el("phase").textContent=names[step];
  save();
}
function navigate(returning) {
  const goal=returning?room.home:room.inspection;
  path=plan(pose,goal);index=0;
  if(!path){path=[];finish("navigation_failed");return}
  active.goal=goal;active.progress=0;enter(returning?"returning":"outbound");
}
function frame(run) {
  if(active!==run)return;
  try{
    const time=performance.now(),dt=time-run.last;run.last=time;
    if(dt>500)return finish("interrupted");
    const step=run.report.step;
    if(step==="outbound"||step==="returning"){
      run.progress+=dt*.0012;
      while(index+1<path.length && path[index+1].m<=run.progress) {
        traveled+=path[index+1].m-path[index].m;pose=path[++index];
      }
      paint();
      if(index===path.length-1)enter(step==="outbound"?"checking":"parking");
    }else if(step==="capture"){
      run.report.snapshot=canvas.toDataURL("image/png");
      if(!run.report.snapshot.startsWith("data:image/png;base64,"))throw Error("Snapshot unavailable");
      run.report.captured=now();save();navigate(true);
    }else if(time-run.changed>=450){
      if(distance(pose,run.goal)>.02||headingError(pose,run.goal)>.02)return finish("navigation_failed");
      if(step==="parking")return finish("completed");
      enter("capture");
    }
    if(active===run)requestAnimationFrame(()=>frame(run));
  }catch(e){fault(e)}
}
function reset() {
  pose=room.starts[el("origin").selectedIndex];path=[];index=0;traveled=0;paint();
}
el("origin").onchange=reset;
el("start").onclick=()=>{
  if(active||!ready||document.hidden)return;
  try{
    reset();
    const report={id:Date.now()+"-"+Math.random().toString(36).slice(2,9),simulation:true,map:room.id,
      start:pose,inspection:room.inspection,home:room.home,started:now(),completed:[],elapsedMs:0};
    const began=performance.now();
    active={report,began,last:began};reports=[report,...reports.slice(0,9)];
    buttons();navigate(false);if(active)frame(active);
  }catch(e){fault(e)}
};
el("stop").onclick=()=>finish("operator_canceled");
el("block").onclick=()=>finish("path_blocked");
el("lose").onclick=()=>finish("localization_lost");
document.addEventListener("visibilitychange",()=>{if(document.hidden)finish("interrupted")});
window.addEventListener("pagehide",()=>finish("interrupted"));
reset();
try{
  reports=JSON.parse(localStorage.getItem(storageKey)||"[]");
  for(const r of reports)if(!r.outcome){r.outcome="interrupted";r.interruptedStep=r.step;r.ended=now()}
  save();ready=true;buttons();
}catch(e){fault(e)}
