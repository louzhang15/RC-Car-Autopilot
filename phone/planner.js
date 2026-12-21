"use strict";
// Metres, positive y down the map, clockwise headings in radians.
// A circular envelope bounds the whole simulated vehicle at every heading.
const room = {id:"studio-1", width:6, height:4, radius:0.56, envelope:0.24,
  home:{x:1.1,y:2.8,a:Math.PI}, inspection:{x:4.8,y:1.2,a:0},
  starts:[{x:1.1,y:2.8,a:Math.PI},{x:1.5,y:1.1,a:0},{x:3.1,y:3.2,a:-Math.PI/2}]};
const tau=2*Math.PI;
const turn=a=>((a%tau)+tau)%tau;
const distance=(p,q)=>Math.hypot(p.x-q.x,p.y-q.y);
const headingError=(p,q)=>Math.abs(turn(p.a-q.a+Math.PI)-Math.PI);
function inside(p,map) {
  const r=map.envelope;
  return p.x>=r && p.x<=map.width-r && p.y>=r && p.y<=map.height-r;
}
// Four forward arc-line-arc candidates. Reject infeasible tangents and wall crossings.
function plan(start,goal,map=room) {
  if(!inside(start,map)||!inside(goal,map)) return null;
  const R=map.radius;
  function center(p,s) {return {x:p.x-s*R*Math.sin(p.a), y:p.y+s*R*Math.cos(p.a)}}
  let best=null;
  for(const s of [-1,1]) for(const t of [-1,1]) {
    const u=center(start,s),v=center(goal,t),d=distance(u,v);
    if(d<1e-8 || d<Math.abs(t-s)*R) continue;
    const h=Math.atan2(v.y-u.y,v.x-u.x)-Math.asin((t-s)*R/d);
    const line=Math.sqrt(Math.max(0,d*d-((t-s)*R)**2));
    const path=[{...start,m:0}];
    function segment(length,k) {
      const p=path[path.length-1], n=Math.ceil(length/.015);
      for(let i=1;i<=n;i++) {
        const l=i*length/n,a=p.a+k*l;
        const x=p.x+(k?(Math.sin(a)-Math.sin(p.a))/k:l*Math.cos(a));
        const y=p.y+(k?(Math.cos(p.a)-Math.cos(a))/k:l*Math.sin(a));
        path.push({x,y,a,m:p.m+l});
      }
    }
    segment(R*turn(s*(h-start.a)),s/R);
    segment(line,0);
    segment(R*turn(t*(goal.a-h)),t/R);
    const end=path[path.length-1];
    if(distance(end,goal)>1e-6||headingError(end,goal)>1e-6||!path.every(p=>inside(p,map))) continue;
    if(!best||end.m<best[best.length-1].m) best=path;
  }
  return best;
}
if(typeof module!=="undefined") module.exports={plan,room,inside,distance,headingError};
