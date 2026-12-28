// Offline phone contract test. Every network request is answered by the fixture below.
import assert from 'node:assert/strict';
import { registerHooks } from 'node:module';
import { pathToFileURL } from 'node:url';
import path from 'node:path';
const root = path.resolve(import.meta.dirname, '../web');
const app = pathToFileURL(root + '/apps/web/src/device/assistant/').href;
const protocol = pathToFileURL(root + '/packages/protocol/src/').href;
const js = code => 'data:text/javascript,' + encodeURIComponent(code);
const mocks = new Map([
  ['solid-js',js('export const createEffect=(read, effect)=>effect(read()), createSignal=(x)=>[()=>x,y=>x=y]')],
  ['../menus', js("export const gitToolsPath='/system/git', infoHref='/info'")],
  ['../settings/queries',js('export const catalogLinks=()=>new Map([["Accel0","/settings/Accel0"]])')],
  ['@carrot/protocol',js('export { apiJson, HttpError } from "'+protocol+'http.ts";export const supportsFeature=(meta,key)=>meta.supported_features.includes(key)')],
]);
registerHooks({ resolve(id, ctx, next) {
  if (mocks.has(id)) return {shortCircuit:true,url:mocks.get(id)};
  if (ctx.parentURL?.startsWith(app) && id.startsWith('./') && !id.endsWith('.ts')) id+='.ts';
  return next(id,ctx);
}});
const cred='t'.repeat(43), token='x'.repeat(43);
const state = new Map([['carrot.assistant.session.v1', JSON.stringify({browser_token:token,expires_at:null})]]);
for(const r of ['drive','settings','tools']) state.set('carrot-assistant-'+r+'-v1',cred);
const caps = {supported_features:['assistant_move','assistant_drive','assistant_tools','assistant_settings']};
let pending, timer, link, resumes;
const ack=[],local=[];
globalThis.location = new URL('http://192.168.1.34:7000');
globalThis.HTMLElement=class {};
globalThis.document={hidden:false,addEventListener:(_,fn)=>{resumes=fn},querySelector:()=>null};
globalThis.window={setTimeout:fn=>{timer=fn;return 1},localStorage:{getItem:key=>state.get(key)}};
globalThis.localStorage=window.localStorage;
globalThis.requestAnimationFrame=fn=>fn();
globalThis.fetch=async(url,opt)=>{
  const target = new URL(url);
  const body=JSON.parse(opt.body);
  assert.equal(opt.credentials,'omit');
  if(target.origin === location.origin){
    assert.equal(body.token,cred);
    local.push(body);
    if (body.action==='disable') return Response.json({status:'disabled'});
    if(body.action==='speeds') return Response.json({status:'speeds',vehicle_speed_kph:53.6,set_speed_kph:60,sample_age_ms:45});
    if(target.pathname.endsWith('drive'))return Response.json({status:'drive',state:'waiting',id:body.command.id});
    if(target.pathname.endsWith('tools'))return Response.json({status:'result',result:{status:'needs_input',action:'assistant'}});
    return Response.json({status:'result',result:{status:'read',name:'Accel0',current:240,min:1,max:300,step:10}});
  }
  assert.equal(target.origin,'https://carrot-mcp.shind0.synology.me');
  assert.equal(opt.headers.Authorization,'Bearer '+token);
  assert.ok(!opt.body.includes(cred));
  const op=target.pathname.split('/').pop();
  if(op==='poll_wait'||op==='poll') return Response.json(pending);
  if(op==='disconnect')return Response.json({disconnected:true});
  if(op==='inspect')return Response.json({connected:true,account_linked:true,label:location.host,expires_at:null});
  ack.push({op,body});
  return Response.json({ok:true});
};
const {phoneRelay,connection}=await import(app+'relay.ts');
const {createCommands}=await import(app+'commands.ts');
assert.equal(phoneRelay(caps),true);
assert.equal(phoneRelay({supported_features:['assistant_move']}),false);
assert.equal((await connection(true,{action:'inspect',browser_token:token},new AbortController().signal)).status,'linked');
function cmd(id,op,fields){return {id:id.repeat(43),operation:op,expires_at:Date.now()+4500,...fields};}
const tick=()=>new Promise(r=>setImmediate(r));
pending={drive_command:cmd('a','execute',{action:'speed_set',value:60}),speed_read:{id:'q'.repeat(43)}};
createCommands({settings:{capabilities:()=>caps,catalog:()=>({})},locale:()=> 'ko',navigate:href=>{link=href;location.pathname=href}});
await tick();
assert.deepEqual(ack.map(v=>v.op),['drive_ack','speed_read_ack']);
assert.equal(ack[0].body.result.status,'waiting');
assert.equal(ack[1].body.result.vehicle_speed_kph,53.6);
timer();await tick();
assert.equal(local[2].command.operation,'status');
pending={drive_command:cmd('b','execute',{action:'lane_right'}),settings_command:cmd('c','read',{name:'Accel0'}),tools_command:cmd('d','open',{action:'assistant'}),command:{...cmd('e','open',{name:'Accel0'}),status:'queued'}};
timer();await tick();
assert.deepEqual(ack.slice(4).map(v=>v.op),['drive_ack','settings_ack','tools_ack','ack']);
assert.equal(ack[5].body.result.current,240);
assert.equal(ack[6].body.result.status,'opened');
assert.equal(link,'/settings/Accel0');
document.hidden=true;timer();await tick();assert.equal(ack.length,8);
document.hidden=false;state.delete('carrot-assistant-drive-v1');
pending={drive_command:cmd('f','execute',{action:'gap_max'})};resumes();await tick();
assert.equal(ack.at(-1).body.result.reason,'device_permission');
const res=await connection(true,{action:'disconnect',browser_token:token,credentials:{settings:cred,tools:cred}},new AbortController().signal);
assert.equal(res.status,'disconnected');
assert.equal(local.filter(a=>a.action==='disable').length,2);
console.log('PASS account restore, speed and lane order, speed read, retry/status, setting, tools, screen, hidden, missing grant, disconnect');
