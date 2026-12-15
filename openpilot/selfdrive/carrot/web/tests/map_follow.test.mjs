import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

const source = await readFile(new URL("../js/shared/map_follow.js",import.meta.url),"utf8");
function harness() {
  const ticks=[], delays=[], calls=[], labels=[];
  let expired=0, images=0;
  const ctx = new Proxy({
    rotate: angle => calls.push(angle),
    measureText: () => ({width:140}),
    fillText: s => labels.push(s),
  }, {get:(t,k) => t[k] || (()=>{})});
  const canvas = {style:{},dataset:{},getContext:()=>ctx,setAttribute(){}};
  const env = {
    document:{hidden:false,createElement:()=>canvas},
    performance:{now:()=>100},
    Image:class {async decode(){images++;}},
    requestAnimationFrame: fn=>ticks.push(fn),
    cancelAnimationFrame(){}, setTimeout:(fn,ms)=>delays.push([fn,ms]),clearTimeout(){},
  };
  vm.runInNewContext(source,env);
  const follow=env.CarrotMapFollow.create({parentElement:{style:{},append(){}}},()=>expired++);
  return {follow,canvas,env,ticks,delays,calls,labels,expired:()=>expired,images:()=>images};
}
const frame = {id:"one",png:"YWJj",at:2,position:[0,0],bearing:359,view:300,width:660,
  ego:0.72,ttl:1000,route:[[0,1],[0,0],[1,0]],label:"? TURN > 170 M",reason:"branch_mismatch"};
test("camera rotates through north, never the long way, without extrapolation",async()=>{
  const {follow,ticks,calls,images,labels,canvas}=harness();
  assert.equal(await follow.show(frame,80,()=>true),true);
  assert.match(follow.url(),/bg=one/);
  assert.equal(canvas.dataset.matchReason,"branch_mismatch");
  assert.equal(await follow.show({...frame,png:null,at:2.25,bearing:1,position:[1,1],label:"RAMP"},80,()=>true),true);
  ticks.shift()(225);
  assert.ok(Math.abs(calls.at(-1))<0.00001);
  ticks.shift()(350);
  assert.equal(ticks.length,0);
  assert.equal(labels.at(-1),"RAMP");
  assert.equal(images(),1);
});
test("repeat responses cannot renew a stale frame and reset drops all cached layers",async()=>{
  const {follow,delays,expired}=harness();
  await follow.show(frame,80,()=>true);
  await follow.show(frame,99,()=>true);
  assert.equal(delays.length,1);
  assert.equal(delays[0][1],980);
  delays[0][0]();
  assert.equal(expired(),1);
  assert.equal(follow.active(),false);
  assert.ok(follow.url().endsWith("bg="));
  await assert.rejects(()=>follow.show({...frame,png:undefined},90,()=>true));
});
test("reject a delayed response after source change, hidden page or expiry",async()=>{
  const {follow,env}=harness();
  assert.equal(await follow.show(frame,80,()=>false),false);
  env.document.hidden=true;
  assert.equal(await follow.show(frame,80,()=>true),false);
  env.document.hidden=false;
  await assert.rejects(()=>follow.show({...frame,ttl:15},80,()=>true));
  assert.equal(follow.active(),false);
});
test("brief rematch keeps roads alone, then drops them even if repeated",async()=>{
  const {follow,labels,delays,canvas}=harness();
  await follow.show(frame,80,()=>true);
  assert.ok(follow.roadsOnly());
  assert.ok(follow.roadsOnly());
  assert.equal(canvas.dataset.matchReason,"route_match");
  assert.equal(labels.length,1);
  assert.equal(delays.length,2);
  assert.equal(delays[1][1],400);
  delays[1][0]();
  assert.equal(follow.active(),false);
});
test("a matching previous layer rebases the camera across a tile boundary",async()=>{
  const {follow,ticks,calls}=harness();
  await follow.show(frame,80,()=>true);
  await follow.show({...frame,id:"next",previous:["one",[-5,2],1],at:2.25,bearing:1},80,()=>true);
  ticks.shift()(225);
  assert.ok(Math.abs(calls.at(-1))<0.00001);
  ticks.shift()(350);
  assert.equal(ticks.length,0);
});

test("a route-free locator rotates the true-north backdrop to put travel up", async () => {
  for (const [bearing, east, down] of [[90, 1, 0], [180, 0, 1], [-90, -1, 0]]) {
    const {follow, calls} = harness();
    await follow.show({...frame, bearing, route: [], label: null}, 80, () => true);
    const angle = calls.at(-1);
    assert.ok(Math.abs(east * Math.cos(angle) - down * Math.sin(angle)) < 1e-8);
    assert.ok(Math.abs(east * Math.sin(angle) + down * Math.cos(angle) + 1) < 1e-8);
  }
});

test("one-second turns interpolate, while stale or near-opposite frames never sweep the camera", async () => {
  const {follow, ticks, calls} = harness();
  const locator = {...frame, bearing: 0, route: [], label: null};
  await follow.show(locator, 80, () => true);
  await follow.show({...locator, png: null, at: 3, bearing: 90}, 80, () => true);
  ticks.shift()(260);
  assert.ok(Math.abs(calls.at(-1) + Math.PI / 4) < 1e-8);
  ticks.shift()(420);
  assert.equal(ticks.length, 0);
  assert.equal(await follow.show({...locator, png: null, at: 2.5}, 80, () => true), false);
  assert.ok(Math.abs(calls.at(-1) + Math.PI / 2) < 1e-8);
  await follow.show({...locator, png: null, at: 4, bearing: 270}, 80, () => true);
  assert.equal(ticks.length, 0);
  assert.ok(Math.abs(calls.at(-1) + 3 * Math.PI / 2) < 1e-8);
});
