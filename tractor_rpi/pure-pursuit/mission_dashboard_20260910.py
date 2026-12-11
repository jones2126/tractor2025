#!/usr/bin/env python3
"""Local web dashboard for starting and monitoring the 62 Collins master mission."""

from __future__ import annotations

import argparse
import csv
import ipaddress
import json
import math
import os
import re
import secrets
import signal
import socket
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib import error as urllib_error
from urllib import request as urllib_request
from urllib.parse import parse_qs, urlparse


REPO = Path(__file__).resolve().parents[2]
PACKAGE = (
    REPO / "field_testing" / "sites" / "62_Collins_multi_boundary_20260915"
    / "mission_plans" / "20260915_master_boundary_replay"
)
MISSION = (
    PACKAGE / "generated_rings_only"
    / "62_Collins_rings_only_resume_wp0091_20260916.txt"
)
AUDIT = (
    PACKAGE / "generated_rings_only"
    / "62_Collins_rings_only_resume_wp0091_audit_20260916.csv"
)
LAUNCHER = PACKAGE / "run_62_Collins_partial_rings_field_test_20260916.sh"
CONTROL_PORT = 6011
TELEMETRY_PORT = 6012
STATUS_PORT = 6003
CMD_VEL_PORT = 6004
GPS_DASHBOARD_PORT = 6013
TRACTOR_ZEROTIER_IP = "192.168.193.76"
PREFERRED_LAN_CLIENT_IP = os.environ.get(
    "TRACTOR_DASHBOARD_CLIENT_IP", "192.168.10.48"
)
NTFY_TOPIC_URL = "https://ntfy.sh/rpi-tractor01-jones2126"
EXPECTED_CONFIRMATION = "RUN PARTIAL RINGS BLADES OFF"
PHONE_DIAGNOSTICS_PATH = Path(
    os.environ.get(
        "TRACTOR_PHONE_DIAGNOSTICS_PATH",
        "/run/tractor-phone-control/diagnostics.json",
    )
)


HTML = r'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Tractor01 mission control</title>
<style>
:root{color-scheme:dark;font-family:system-ui,sans-serif}*{box-sizing:border-box}body{margin:0;background:#101418;color:#e8edf2}main{max-width:1500px;margin:auto;padding:14px}h1{margin:.2rem 0;font-size:1.5rem}.toolbar{display:flex;gap:10px;align-items:center;flex-wrap:wrap;padding:12px 0}.button{border:0;border-radius:6px;padding:12px 18px;font-weight:700;cursor:pointer}.button:disabled{opacity:.4;cursor:not-allowed}.start{background:#2fb344;color:#fff}.pause{background:#e03131;color:#fff}.resume{background:#1971c2;color:#fff}.guide{background:#f08c00;color:#111}.guide.active{background:#ffd43b}.messages{background:#495057;color:#fff}.badge{padding:7px 10px;border-radius:999px;background:#343a40;font-weight:700}.ok{background:#19713c}.warn{background:#9c640c}.bad{background:#9b2226}.auto-gate{border:3px solid #e03131;border-radius:8px;background:#501b20;padding:14px 18px;margin:0 0 10px;font-size:1.15rem;font-weight:800}.auto-gate small{display:block;margin-top:4px;font-size:.85rem;font-weight:600}.auto-gate.ok{border-color:#51cf66;background:#14532d}.auto-gate.warn{border-color:#ffd43b;background:#5f4608}.layout{display:grid;grid-template-columns:minmax(0,2fr) minmax(330px,1fr);gap:14px}svg{width:100%;height:min(78vh,850px);background:#182028;border:1px solid #52606d}.side{min-width:0}.facts{display:grid;grid-template-columns:1fr 1fr;gap:1px;background:#52606d;border:1px solid #52606d}.fact{background:#182028;padding:8px;min-height:58px}.fact span{display:block;color:#9fb0bf;font-size:.78rem}.fact b{font-size:.96rem}.output{height:180px;overflow:auto;white-space:pre-wrap;background:#080b0d;border:1px solid #52606d;padding:8px;font:12px ui-monospace,monospace;margin-top:10px}.note{color:#b8c5cf;margin:.3rem 0 0}.mission{fill:none;stroke:#708090;stroke-width:1}.trail{fill:none;stroke:#35d0ba;stroke-width:2}.to-target{stroke:#ff5d8f;stroke-width:1.7;stroke-dasharray:5 3}.to-start{stroke:#ff922b;stroke-width:2.5;stroke-dasharray:8 4}.start-label{fill:#fff3bf;font:bold 16px system-ui,sans-serif;paint-order:stroke;stroke:#101418;stroke-width:4px}.heading{stroke:#ffd43b;stroke-width:2}.tractor{fill:#ffd43b;stroke:#111;stroke-width:1}.target{fill:#ff5d8f}.startpoint{fill:#2fb344}.endpoint{fill:#e03131}.progressbar{width:100%;height:9px;background:#343a40;border-radius:5px;overflow:hidden}.progressbar div{height:100%;background:#35d0ba;width:0}.safety{border-left:5px solid #e03131;background:#291719;padding:9px 12px;margin-bottom:10px}@media(max-width:850px){.layout{grid-template-columns:1fr}svg{height:60vh}.facts{grid-template-columns:1fr 1fr}}
</style></head><body><main>
<h1>Tractor01 — 62 Collins clear-sky resume</h1>
<p class="note">Resumes at source waypoint 91. Recovery stays in the current phase and may advance at most 30 m.</p>
<div class="toolbar"><button id="guide" class="button guide">START VOICE GUIDANCE</button><button id="start" class="button start">START MISSION</button><button id="pause" class="button pause" disabled>PAUSE</button><button id="clearPause" class="button resume" disabled>CLEAR PAUSE</button><button id="messages" class="button messages">OPEN MESSAGES</button><span id="state" class="badge">CONNECTING</span><span id="age" class="badge">No telemetry</span></div>
<div class="safety"><b>Keep the handheld with you.</b> After a browser Pause: select handheld Pause, press CLEAR PAUSE, confirm HANDHELD PAUSE, then select Auto.</div>
<div id="autoGate" class="auto-gate">AUTO NOT READY — START MISSION<small>The controller must be live and control must be in Pause.</small></div>
<div class="progressbar"><div id="progress"></div></div>
<div class="layout"><svg id="map" viewBox="0 0 900 760" role="img" aria-label="Planned mission and live tractor path"></svg><div class="side"><div class="facts" id="facts"></div><div id="output" class="output"></div></div></div>
</main><script>
const key=new URLSearchParams(location.search).get('key')||'';
const headers={'Content-Type':'application/json','X-Operator-Key':key};
const svg=document.getElementById('map'),facts=document.getElementById('facts'),stateEl=document.getElementById('state'),ageEl=document.getElementById('age'),autoGate=document.getElementById('autoGate'),out=document.getElementById('output');
const guideBtn=document.getElementById('guide'),startBtn=document.getElementById('start'),pauseBtn=document.getElementById('pause'),clearPauseBtn=document.getElementById('clearPause'),messagesBtn=document.getElementById('messages'),progress=document.getElementById('progress');
const TRAIL_SECONDS=30,SAFETY_VOICE_REPEAT_SECONDS=10,CONTROL_STABLE_MS=5000,LINK_RECOVERY_LOCKOUT_MS=10000;let DATA=null,trailPoints=[],voiceGuidance=false,lastGuidanceAt=0,lastGuidanceKey='',missionWasActive=false,missionHasDriven=false,safetyStopActive=false,lastSafetyVoiceKey='',lastSafetyVoiceAt=0,controlFreshSinceMs=0,linkRecoveryUntilMs=0,lastGoodAtMs=0,lastControllerGoodAtMs=0,lastFactsHtml='';const NS='http://www.w3.org/2000/svg';
const el=(n,a={})=>{const x=document.createElementNS(NS,n);for(const[k,v]of Object.entries(a))x.setAttribute(k,v);return x};
let sx=x=>x,sy=y=>y,trail,tractor,target,targetLine,startLine,startLabel,heading;
function pathD(points){return points.map((p,i)=>(i?'L':'M')+sx(p.x).toFixed(1)+' '+sy(p.y).toFixed(1)).join(' ')}
function setupMap(){const xs=DATA.path.map(p=>p.x),ys=DATA.path.map(p=>p.y),pad=15,minX=Math.min(...xs)-pad,maxX=Math.max(...xs)+pad,minY=Math.min(...ys)-pad,maxY=Math.max(...ys)+pad;const scale=Math.min(830/(maxX-minX),700/(maxY-minY));const ox=35+(830-(maxX-minX)*scale)/2,oy=725-(700-(maxY-minY)*scale)/2;sx=x=>ox+(x-minX)*scale;sy=y=>oy-(y-minY)*scale;const mission=el('path',{class:'mission',d:pathD(DATA.path)});trail=el('path',{class:'trail'});targetLine=el('line',{class:'to-target',visibility:'hidden'});startLine=el('line',{class:'to-start',visibility:'hidden'});startLabel=el('text',{class:'start-label','text-anchor':'middle'});heading=el('line',{class:'heading',visibility:'hidden'});tractor=el('circle',{class:'tractor',r:7,visibility:'hidden'});target=el('circle',{class:'target',r:5,visibility:'hidden'});const s=DATA.path[0],e=DATA.path.at(-1);svg.append(mission,trail,el('circle',{class:'startpoint',cx:sx(s.x),cy:sy(s.y),r:6}),el('rect',{class:'endpoint',x:sx(e.x)-5,y:sy(e.y)-5,width:10,height:10}),targetLine,startLine,startLabel,heading,tractor,target)}
function fmt(v,d=2){return v===null||v===undefined||v===''?'—':Number(v).toFixed(d)}function fact(l,v){return `<div class="fact"><span>${l}</span><b>${v}</b></div>`}function mode(v){return Number(v)===2?'Pause':Number(v)===1?'Manual':Number(v)===0?'Auto':'—'}function phoneMode(v){return Number(v)===0?'Pause':Number(v)===1?'Manual':Number(v)===2?'Auto':Number(v)===3?'E-stop':Number(v)===4?'Reset/Pause':'—'}
async function api(path,method='GET',body=null){const r=await fetch(path,{method,headers,body:body?JSON.stringify(body):null});const j=await r.json();if(!r.ok)throw Error(j.error||r.statusText);return j}
async function command(name){try{if(name==='start'&&!confirm('Start the reviewed clear-sky resume mission at source waypoint 91 with blades off? Confirm the tractor-router power is regulated, its battery is above the field minimum under load, and its low-voltage alarm is active. The launcher will require RTK Fixed, fixed-carrier heading, a 0.80-1.30 m baseline, and heading accuracy at or below 1 degree. Keep phone control in Pause until the controller says READY FOR GUARDED AUTO.'))return;const body=name==='start'?{confirmation:'RUN PARTIAL RINGS BLADES OFF'}:{};await api('/api/'+name,'POST',body)}catch(e){alert(e.message)}}
startBtn.onclick=()=>command('start');pauseBtn.onclick=()=>command('pause');clearPauseBtn.onclick=()=>command('clear-pause');
messagesBtn.onclick=()=>window.open('/messages?key='+encodeURIComponent(key),'_blank');
function finite(v){return v!==null&&v!==undefined&&v!==''&&Number.isFinite(Number(v))}
function axisText(value,positive,negative){if(Math.abs(value)<.1)return '';return Math.abs(value).toFixed(1)+' m '+(value>0?positive:negative)}
function signedAngle(target,current){return (Number(target)-Number(current)+540)%360-180}
function clockDirection(angle){let hour=Math.round(Number(angle)/30);hour=((hour%12)+12)%12;return hour===0?12:hour}
function speak(text){if(!voiceGuidance||!('speechSynthesis' in window))return;window.speechSynthesis.cancel();const utterance=new SpeechSynthesisUtterance(text);utterance.rate=.9;utterance.volume=1;window.speechSynthesis.speak(utterance)}
function stopGuidance(message='Voice guidance stopped.'){
  voiceGuidance=false;guideBtn.textContent='START VOICE GUIDANCE';guideBtn.classList.remove('active');
  if('speechSynthesis' in window)window.speechSynthesis.cancel();
  if(message){const utterance=new SpeechSynthesisUtterance(message);utterance.rate=.9;window.speechSynthesis.speak(utterance)}
}
guideBtn.onclick=()=>{
  if(voiceGuidance){stopGuidance();return}
  if(!('speechSynthesis' in window)){alert('This browser does not provide voice guidance. Open this dashboard in Chrome, Edge, or Safari on the phone.');return}
  voiceGuidance=true;lastGuidanceAt=0;lastGuidanceKey='';lastSafetyVoiceKey='';lastSafetyVoiceAt=0;guideBtn.textContent='STOP VOICE GUIDANCE';guideBtn.classList.add('active');
};
function missionSafetyVoice(s,handheldPaused){
  if(!voiceGuidance)return;
  const c=s.controller||{},reason=String(c.wait_reason||''),driving=c.driving===true||String(c.driving).toLowerCase()==='true';
  if(driving){missionHasDriven=true;safetyStopActive=false;lastSafetyVoiceKey='driving';return}
  if(!missionHasDriven)return;
  let key='',message='';
  if(reason.includes('RADIO_LOSS')||reason.includes('stale or no Teensy status')){
    key='radio-loss';message='Safety stop. Handheld radio link lost. Keep the tractor stopped and restore the radio link.';safetyStopActive=true;
  }else if(reason.includes("fix_quality=")||reason.includes('stale or no GPS')){
    key='position-loss';message='Safety stop. RTK position lost. Select handheld Pause. Waiting for RTK Fixed.';safetyStopActive=true;
  }else if(reason.includes('headValid=False')||reason.includes('heading carrier=')||reason.includes('heading accuracy=')||reason.includes('heading baseline')){
    key='heading-loss';message='Safety stop. Heading solution lost. Select handheld Pause. Waiting for fixed heading.';safetyStopActive=true;
  }else if(safetyStopActive&&reason.startsWith('GPS/heading stable for')){
    key='safety-recovering';message='GPS and heading have returned. Keep the tractor stopped while the safety timer verifies stability.';
  }else if(safetyStopActive&&reason.includes('operator acknowledgement required')){
    key='safety-ready-cycle';message='GPS and heading are stable. Select handheld Pause, then return to Auto when the path is clear.';
  }else if(safetyStopActive&&handheldPaused){
    key='safety-ready-auto';message='GPS and heading are stable and Pause is acknowledged. Return to Auto only when the path is clear.';
  }else if(safetyStopActive&&reason.includes('reacquisition blocked')){
    key='reacquire-blocked';message='Path recovery is blocked. Keep the tractor in Pause and review the dashboard.';
  }else{return}
  const now=Date.now()/1000;
  if(key!==lastSafetyVoiceKey||now-lastSafetyVoiceAt>=SAFETY_VOICE_REPEAT_SECONDS){speak(message);lastSafetyVoiceKey=key;lastSafetyVoiceAt=now;if(navigator.vibrate)navigator.vibrate(key.includes('loss')?[400,150,400]:[200,100,200])}
}
function updateVoiceGuidance(s,p,heading,startDistance,toStartX,toStartY,handheldPaused){
  if(!voiceGuidance)return;
  if(s.mission_active){
    if(!missionWasActive){missionWasActive=true;missionHasDriven=false;safetyStopActive=false;lastSafetyVoiceKey='';lastSafetyVoiceAt=0;speak('Mission active. Safety voice monitoring enabled.')}
    missionSafetyVoice(s,handheldPaused);return
  }
  if(missionWasActive){missionWasActive=false;missionHasDriven=false;safetyStopActive=false;lastSafetyVoiceKey='';lastSafetyVoiceAt=0}
  const now=Date.now()/1000,g=s.gps||{},gpsFresh=s.gps_age_s!=null&&s.gps_age_s<1;
  let message='',key='',interval=10;
  if(!gpsFresh||!p||startDistance==null){message='Waiting for fresh GPS position.';key='no position';interval=10}
  else if(!finite(heading)||g.headValid!==true){message='Position is available, but heading is not valid. Stop until heading recovers.';key='no heading';interval=8}
  else if(startDistance>1.5){
    const bearing=(Math.atan2(toStartX,toStartY)*180/Math.PI+360)%360,relative=signedAngle(bearing,heading),clock=clockDirection(relative);
    const rounded=startDistance>=20?Math.round(startDistance):Math.round(startDistance*2)/2;
    message=`${rounded} meters to start, at ${clock} o'clock.`;
    if(g.fix_quality!=='RTK Fixed')message+=' Warning, position is not RTK Fixed.';
    key=`approach-${Math.round(startDistance)}-${clock}-${g.fix_quality}`;interval=startDistance>15?10:startDistance>5?6:4;
  }else{
    const headingError=signedAngle(DATA.start_heading_deg,heading),headingGood=Math.abs(headingError)<=20;
    const qualityGood=g.fix_quality==='RTK Fixed'&&g.headValid===true&&String(g.carrier||'').toLowerCase()==='fixed'&&finite(g.relpos_length_m)&&Number(g.relpos_length_m)>=.8&&Number(g.relpos_length_m)<=1.3&&finite(g.relpos_heading_accuracy_deg)&&Number(g.relpos_heading_accuracy_deg)<=1;
    interval=3;
    if(!headingGood){message=`Inside the start circle. Align heading: turn ${headingError>0?'right':'left'} ${Math.round(Math.abs(headingError))} degrees. Target heading ${Math.round(DATA.start_heading_deg)}.`;key=`align-${Math.round(headingError/5)}`}
    else if(!qualityGood){message='Position and heading alignment are good, but the RTK heading quality check is not ready.';key='quality not ready'}
    else if(!handheldPaused){message='Stop. Position and heading are ready. Select handheld Pause.';key='ready select pause'}
    else{message='Start position, heading, and GPS checks are ready. Keep the handheld in Pause and press Start Mission when ready.';key='ready';interval=10}
  }
  const urgentChange=key!==lastGuidanceKey&&['no position','no heading','quality not ready','ready select pause','ready'].includes(key);
  if(now-lastGuidanceAt>=interval||urgentChange){speak(message);lastGuidanceAt=now;lastGuidanceKey=key;if(key==='ready'&&navigator.vibrate)navigator.vibrate([250,100,250])}
}
function localClock(ms){return ms?new Date(ms).toLocaleTimeString():'never'}
function dashboardAccessPath(){
  const host=location.hostname;
  if(host.startsWith('192.168.193.'))return 'ZeroTier dashboard link';
  if(host.startsWith('192.168.8.'))return 'Onboard-router dashboard link';
  if(host.startsWith('192.168.10.'))return 'TractorField dashboard link';
  return host||'unknown dashboard link';
}
function showTelemetryLost(reason){
  startBtn.disabled=true;pauseBtn.disabled=true;clearPauseBtn.disabled=true;
  stateEl.textContent='TELEMETRY LOST — STATE UNKNOWN';stateEl.className='badge bad';
  const browserAge=lastGoodAtMs?Math.max(0,(Date.now()-lastGoodAtMs)/1000):null;
  ageEl.textContent=(browserAge==null?'No successful telemetry':'Browser telemetry age '+browserAge.toFixed(1)+' s')+' · last good '+localClock(lastGoodAtMs);
  ageEl.className='badge bad';
  autoGate.className='auto-gate';
  autoGate.innerHTML='TELEMETRY LOST — DO NOT TRUST DISPLAY<small>'+reason+'. Select Pause on the phone and confirm live state before any guarded re-arm.</small>';
  facts.innerHTML=fact('Telemetry status','STALE — VALUES BELOW ARE HISTORICAL')+fact('Last good dashboard update',localClock(lastGoodAtMs))+(lastFactsHtml||'');
}
function draw(s){
  lastGoodAtMs=Date.now();
  const c=s.controller||{},b=s.bridge||{},g=s.gps||{},st=b.steering||{},tr=b.transmission||{};
  const active=Boolean(s.mission_active);
  const controllerFresh=s.controller_age_s!=null&&s.controller_age_s<1;
  const bridgeFresh=s.bridge_age_s!=null&&s.bridge_age_s<1;
  const gpsFresh=s.gps_age_s!=null&&s.gps_age_s<1;
  const softwarePaused=c.software_paused===true;
  const legacyPaused=bridgeFresh&&Number(st.mode)===2&&Number(tr.mode)===2&&st.state==='PAUSE';
  const waitReason=String(c.wait_reason||'');
  const wifi=b.wifi_control||{},wifiPresent=Object.keys(wifi).length>0;
  const wifiMode=Number(wifi.mode),phonePaused=wifiPresent?wifiMode===0:legacyPaused,phoneAuto=wifiPresent?wifiMode===2:Number(st.mode)===0;
  const nowMs=Date.now(),instantLinkFresh=!wifiPresent||(Number(wifi.heartbeat_fresh)===1&&Number(wifi.estop_latched)===0&&Number(wifi.command_age_ms)<=500);
  if(controllerFresh)lastControllerGoodAtMs=nowMs;
  if(wifiPresent){if(bridgeFresh&&instantLinkFresh){if(!controlFreshSinceMs)controlFreshSinceMs=nowMs}else{controlFreshSinceMs=0;linkRecoveryUntilMs=Math.max(linkRecoveryUntilMs,nowMs+LINK_RECOVERY_LOCKOUT_MS)}}
  const browserStableMs=wifiPresent&&controlFreshSinceMs?nowMs-controlFreshSinceMs:0;
  const controllerStableMs=Number(c.operator_link_stable_s||0)*1000;
  const controlLinkReady=!wifiPresent||(instantLinkFresh&&browserStableMs>=CONTROL_STABLE_MS&&controllerStableMs>=CONTROL_STABLE_MS&&nowMs>=linkRecoveryUntilMs);
  const driving=c.driving===true||String(c.driving).toLowerCase()==='true';
  const autoArmReady=active&&controllerFresh&&bridgeFresh&&gpsFresh&&!softwarePaused&&phonePaused&&controlLinkReady&&waitReason.includes('mode=PAUSE');
  const shownState=softwarePaused?'SOFTWARE PAUSE':phonePaused?'PHONE PAUSE':s.process_state;
  const pauseSource=softwarePaused?'Dashboard software hold':phonePaused?'Phone Pause':'None';
  startBtn.disabled=active;
  pauseBtn.disabled=!active||!controllerFresh||softwarePaused;
  clearPauseBtn.disabled=!active||!controllerFresh||!softwarePaused||!phonePaused;
  clearPauseBtn.title=softwarePaused&&!phonePaused?'Put phone control in Pause before clearing software Pause':'';
  stateEl.textContent=shownState;
  stateEl.className='badge '+(shownState==='RUNNING'?'ok':shownState.includes('PAUSE')||shownState==='WAITING'?'warn':shownState==='FAILED'?'bad':'');
  ageEl.textContent=s.controller_age_s==null?'No controller telemetry':s.controller_age_s.toFixed(1)+' s telemetry age';
  ageEl.className='badge '+(controllerFresh?'ok':'bad');
  if(!active){autoGate.className='auto-gate';autoGate.innerHTML='AUTO NOT READY — START MISSION<small>Start the mission while control remains in Pause.</small>'}
  else if(!controllerFresh){autoGate.className='auto-gate';autoGate.innerHTML='CONTROLLER TELEMETRY STALE — DO NOT SELECT AUTO<small>Last fresh controller telemetry: '+localClock(lastControllerGoodAtMs)+'. Select Pause on the phone and wait for confirmed fresh state.</small>'}
  else if(driving&&phoneAuto&&controlLinkReady){autoGate.className='auto-gate ok';autoGate.innerHTML='AUTO ACTIVE — MISSION DRIVING<small>Continue direct supervision with the physical E-stop available.</small>'}
  else if(wifiPresent&&wifiMode===1){autoGate.className='auto-gate warn';autoGate.innerHTML='MANUAL ACTIVE — MISSION HELD<small>Navigation commands are inhibited. Return to Pause before considering Auto.</small>'}
  else if(wifiPresent&&!controlLinkReady){let remaining=Math.max(0,Math.ceil(Math.max(CONTROL_STABLE_MS-browserStableMs,linkRecoveryUntilMs-nowMs)/1000));autoGate.className='auto-gate warn';autoGate.innerHTML='NETWORK UNSTABLE — REMAIN IN PAUSE<small>Fresh local-router heartbeat must remain stable'+(remaining?' for '+remaining+' more seconds':'')+'. Do not select Auto.</small>'}
  else if(autoArmReady){autoGate.className='auto-gate ok';autoGate.innerHTML='READY FOR GUARDED AUTO<small>Controller and safety inputs are ready. When the route is clear, use guarded Auto.</small>'}
  else{let why=softwarePaused?'Dashboard Pause is active':!phonePaused?'Phone control must be in Pause':waitReason||'Waiting for controller safety gates';autoGate.className='auto-gate';autoGate.innerHTML='DO NOT SELECT AUTO<small>'+why+'</small>'}
  const idx=Number(c.waypoint_idx||0),total=Number(c.waypoints_total||DATA.path.length);
  progress.style.width=(100*Math.min(1,idx/Math.max(1,total))).toFixed(1)+'%';
  let p=null,positionHeading=null;
  if(controllerFresh&&finite(c.pos_x_m)&&finite(c.pos_y_m)){p={x:Number(c.pos_x_m),y:Number(c.pos_y_m)};positionHeading=c.heading_compass_deg}
  else if(gpsFresh&&finite(g.lat)&&finite(g.lon)){p={x:(Number(g.lon)-DATA.origin_lon)*DATA.lon_scale,y:(Number(g.lat)-DATA.origin_lat)*DATA.lat_scale};positionHeading=g.heading_deg}
  let startDistance=null,startDirections='—',toStartX=null,toStartY=null;
  if(p){
    const now=Date.now()/1000;p.t=now;const last=trailPoints.at(-1);
    if(!last||Math.hypot(p.x-last.x,p.y-last.y)>.03||now-last.t>=1)trailPoints.push(p);
    trailPoints=trailPoints.filter(q=>now-q.t<=TRAIL_SECONDS);
    trail.setAttribute('d',pathD(trailPoints));
    tractor.setAttribute('visibility','visible');
    tractor.setAttribute('cx',sx(p.x));tractor.setAttribute('cy',sy(p.y));
    const missionStart=DATA.path[0];toStartX=missionStart.x-p.x;toStartY=missionStart.y-p.y;
    startDistance=Math.hypot(toStartX,toStartY);
    startDirections=[axisText(toStartX,'east','west'),axisText(toStartY,'north','south')].filter(Boolean).join(', ')||'at start';
    if(!controllerFresh){
      startLine.setAttribute('visibility','visible');
      startLine.setAttribute('x1',sx(p.x));startLine.setAttribute('y1',sy(p.y));startLine.setAttribute('x2',sx(missionStart.x));startLine.setAttribute('y2',sy(missionStart.y));
      startLabel.setAttribute('x',(sx(p.x)+sx(missionStart.x))/2);startLabel.setAttribute('y',(sy(p.y)+sy(missionStart.y))/2-8);startLabel.textContent=startDistance.toFixed(1)+' m to start';
    }else{startLine.setAttribute('visibility','hidden');startLabel.textContent=''}
    if(controllerFresh&&finite(c.target_x_m)&&finite(c.target_y_m)){
      const q={x:Number(c.target_x_m),y:Number(c.target_y_m)};
      target.setAttribute('visibility','visible');targetLine.setAttribute('visibility','visible');
      target.setAttribute('cx',sx(q.x));target.setAttribute('cy',sy(q.y));
      targetLine.setAttribute('x1',sx(p.x));targetLine.setAttribute('y1',sy(p.y));targetLine.setAttribute('x2',sx(q.x));targetLine.setAttribute('y2',sy(q.y));
    }
    if(finite(positionHeading)){const h=(90-Number(positionHeading))*Math.PI/180;heading.setAttribute('visibility','visible');heading.setAttribute('x1',sx(p.x));heading.setAttribute('y1',sy(p.y));heading.setAttribute('x2',sx(p.x+2*Math.cos(h)));heading.setAttribute('y2',sy(p.y+2*Math.sin(h)))}
  }
  const phase=(DATA.phases[idx]||'—').replaceAll('_',' ');
  const flags='fixOK='+String(g.relpos_gnss_fix_ok??'—')+' diff='+String(g.relpos_diff_solution??'—')+' valid='+String(g.relpos_valid??'—')+' moving='+String(g.relpos_moving??'—')+' refPosMiss='+String(g.relpos_ref_pos_miss??'—')+' refObsMiss='+String(g.relpos_ref_obs_miss??'—');
  const recoveryRemaining=Math.max(0,Math.ceil((linkRecoveryUntilMs-nowMs)/1000));
  facts.innerHTML=fact('Dashboard access path',dashboardAccessPath())+fact('Authoritative phone mode',phoneMode(wifi.mode))+fact('Recovery lockout',recoveryRemaining?recoveryRemaining+' s remaining':controlLinkReady?'clear':'waiting for stable control')+fact('Last fresh controller telemetry',localClock(lastControllerGoodAtMs))+fact('Distance to mission start',startDistance==null?'—':startDistance.toFixed(2)+' m')+fact('Drive toward start',startDirections)+fact('Mission phase',phase)+fact('Progress',idx+' / '+total+' ('+fmt(100*idx/Math.max(1,total),1)+'%)')+fact('Pause source',pauseSource)+fact('Controller state',c.controller_state||s.process_state)+fact('Wait reason',c.wait_reason||'—')+fact('Target / actual speed',fmt(c.speed_cmd_mps)+' / '+fmt(c.actual_speed_mps)+' m/s')+fact('Cross-track / lateral yt',fmt(c.cross_track_err_m,3)+' / '+fmt(c.yt_m,3)+' m')+fact('Target lookahead',fmt(c.lookahead_dist_m)+' m')+fact('Heading',fmt(positionHeading,1)+'°')+fact('Heading carrier',c.heading_carrier||g.carrier||'—')+fact('Heading baseline',fmt(c.relpos_length_m??g.relpos_length_m,3)+' m')+fact('Heading accuracy',fmt(c.heading_accuracy_deg??g.relpos_heading_accuracy_deg,3)+'°')+fact('RELPOSNED flags',flags)+fact('Heading satellites / C/N0',fmt(g.heading_numSV_used,0)+' / '+fmt(g.heading_cno_mean_dbhz,1)+' dB-Hz')+fact('Steering command',fmt(c.delta_deg,1)+'° / '+fmt(c.steer_normalized))+fact('Steering target / actual',(st.setpoint??'—')+' / '+(st.current??'—'))+fact('Steering error / PWM',(st.error??'—')+' / '+(st.pwm??'—'))+fact('JRK target / feedback',(tr.target??'—')+' / '+(tr.current??'—'))+fact('JRK motor current',tr.motor_current_mA==null?'—':tr.motor_current_mA+' mA')+fact('Wi-Fi heartbeat / steering state',(instantLinkFresh?'fresh':'stale')+' / '+(st.state||'—'))+fact('Phone / low-level modes',phoneMode(wifi.mode)+' / '+mode(st.mode)+' steering / '+mode(tr.mode)+' transmission')+fact('GPS / heading',(c.fix_quality||g.fix_quality||'—')+' / '+(String(c.head_valid??g.headValid).toLowerCase()==='true'?'valid':'invalid'));
  lastFactsHtml=facts.innerHTML;
  updateVoiceGuidance(s,p,positionHeading,startDistance,toStartX,toStartY,phonePaused);
  out.textContent=(s.output||[]).join('\n');out.scrollTop=out.scrollHeight;
}
async function poll(){try{const s=await api('/api/state');draw(s)}catch(e){showTelemetryLost('Dashboard connection failed: '+e.message)}setTimeout(poll,250)}
(async()=>{try{DATA=await api('/api/mission');setupMap();poll()}catch(e){document.body.innerHTML='<main><h1>Dashboard access failed</h1><p>'+e.message+'</p></main>'}})();
</script></body></html>'''


MESSAGES_HTML = r'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Tractor01 mission messages</title><style>
:root{color-scheme:dark;font-family:system-ui,sans-serif}body{margin:0;background:#101418;color:#e8edf2}main{padding:18px;max-width:1400px;margin:auto}.toolbar{display:flex;gap:10px;align-items:center;margin:12px 0;flex-wrap:wrap}.button{border:0;border-radius:6px;padding:11px 17px;background:#1971c2;color:white;font-weight:700;cursor:pointer}#status{color:#b8c5cf}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:8px;margin:12px 0}.card{background:#182028;border:1px solid #52606d;padding:10px}.card small{display:block;color:#9fb0bf}.card strong{font-size:1.05rem}.bad{border-color:#e03131;background:#35191c}.warn{border-color:#f08c00}pre{min-height:45vh;max-height:65vh;overflow:auto;white-space:pre-wrap;user-select:text;background:#080b0d;border:1px solid #52606d;padding:14px;font:15px/1.45 ui-monospace,monospace}
</style></head><body><main><h1>Tractor01 diagnostics and messages</h1><div class="toolbar"><button id="copy" class="button">COPY DIAGNOSTICS + MESSAGES</button><span id="status">Connecting…</span></div><div id="diagnostics" class="grid"></div><pre id="output">Waiting for messages…</pre></main><script>
const key=new URLSearchParams(location.search).get('key')||'',out=document.getElementById('output'),statusEl=document.getElementById('status'),diag=document.getElementById('diagnostics');let lastState={};
const val=v=>v===null||v===undefined?'—':v,card=(label,value,cls='')=>`<div class="card ${cls}"><small>${label}</small><strong>${val(value)}</strong></div>`;
function renderDiagnostics(s){const d=s.phone_diagnostics||{},n=d.ntfy||{},c=s.controller||{},b=s.bridge||{},w=b.wifi_control||{},st=b.steering||{},tr=b.transmission||{},reason=c.wait_reason||d.last_safety_stop_reason||'None';diag.innerHTML=card('Exact stop / wait reason',reason,reason==='None'?'':'warn')+card('Last rejected command',d.last_rejection_reason||'None',d.last_rejection_reason?'warn':'')+card('Accepted-command gap',d.last_command_gap_ms==null?'—':Math.round(d.last_command_gap_ms)+' ms',Number(d.last_command_gap_ms)>500?'bad':'')+card('Session claims / invalidations',val(d.session_claim_count)+' / '+val(d.session_invalidation_count))+card('Phone → server scheduling','See phone scheduler summary and corrected clock-offset samples')+card('Server → bridge age',w.command_age_ms==null?'—':w.command_age_ms+' ms',Number(w.command_age_ms)>500?'bad':'')+card('Pi → Teensy modes',val(st.mode)+' steering / '+val(tr.mode)+' transmission')+card('Pure Pursuit command freshness',c.wait_reason||'driving / no wait reason')+card('ZeroTier transport',d.zerotier_transport||'not measured',d.zerotier_transport==='not_measured'?'warn':'')+card('ntfy queue / acknowledgement',(n.pending_kind?'pending '+n.pending_kind:'none')+' / '+val(n.last_result),n.pending_kind?'warn':'')+card('COMMUNICATIONS DEGRADED',d.communications_degraded?.state||'DISABLED',d.communications_degraded?.enabled?'warn':'');}
async function poll(){try{const r=await fetch('/api/state',{headers:{'X-Operator-Key':key}}),s=await r.json();if(!r.ok)throw Error(s.error||r.statusText);lastState=s;renderDiagnostics(s);const text=(s.output||[]).join('\n')||'No mission messages yet.';if(out.textContent!==text){out.textContent=text;out.scrollTop=out.scrollHeight}const age=s.phone_diagnostics_age_s;statusEl.textContent='Mission: '+s.process_state+' · phone diagnostics '+(age==null?'unavailable':age.toFixed(1)+' s old')}catch(e){statusEl.textContent='Disconnected: '+e.message}setTimeout(poll,500)}
document.getElementById('copy').onclick=async()=>{const text='DIAGNOSTICS\n'+JSON.stringify({process_state:lastState.process_state,controller:lastState.controller,bridge:lastState.bridge,phone_diagnostics:lastState.phone_diagnostics},null,2)+'\n\nMESSAGES\n'+out.textContent;try{if(!navigator.clipboard)throw Error('clipboard unavailable');await navigator.clipboard.writeText(text)}catch(e){const area=document.createElement('textarea');area.value=text;area.style.position='fixed';area.style.opacity='0';document.body.appendChild(area);area.select();document.execCommand('copy');area.remove()}statusEl.textContent='Diagnostics and messages copied'};
poll();
</script></body></html>'''


def json_safe(value):
    """Replace non-finite telemetry floats with JSON null, recursively."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    return value


class MissionState:
    def __init__(self):
        self.lock = threading.Lock()
        self.controller = {}
        self.controller_time = 0.0
        self.bridge = {}
        self.bridge_time = 0.0
        self.gps = {}
        self.gps_time = 0.0
        self.process = None
        self.process_state = "READY"
        self.output = deque(maxlen=500)

    def snapshot(self):
        with self.lock:
            now = time.time()
            phone_diagnostics = {}
            phone_diagnostics_age_s = None
            try:
                phone_diagnostics = json.loads(
                    PHONE_DIAGNOSTICS_PATH.read_text(encoding="utf-8")
                )
                updated_ms = float(phone_diagnostics.get("updated_epoch_ms"))
                phone_diagnostics_age_s = max(0.0, now - updated_ms / 1000.0)
            except (OSError, ValueError, TypeError, json.JSONDecodeError):
                phone_diagnostics = {
                    "available": False,
                    "reason": "phone-control diagnostics file is unavailable",
                }
            return {
                "controller": dict(self.controller),
                "controller_age_s": None if not self.controller_time else now - self.controller_time,
                "bridge": dict(self.bridge),
                "bridge_age_s": None if not self.bridge_time else now - self.bridge_time,
                "gps": dict(self.gps),
                "gps_age_s": None if not self.gps_time else now - self.gps_time,
                "process_state": self.process_state,
                "mission_active": self.process is not None,
                "output": list(self.output),
                "phone_diagnostics": phone_diagnostics,
                "phone_diagnostics_age_s": phone_diagnostics_age_s,
            }


def udp_listener(state, port, kind):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        try: sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError: pass
    sock.bind(("", port)); sock.settimeout(0.5)
    while True:
        try: data, _addr = sock.recvfrom(65535)
        except socket.timeout: continue
        try: message = json.loads(data.decode("utf-8"))
        except (ValueError, UnicodeDecodeError): continue
        with state.lock:
            if kind == "controller":
                state.controller = message; state.controller_time = time.time()
                if message.get("software_paused"):
                    state.process_state = "PAUSED"
                elif state.process_state not in ("COMPLETED", "FAILED"):
                    state.process_state = message.get("controller_state", "RUNNING")
            elif kind == "bridge":
                state.bridge = message; state.bridge_time = time.time()
            else:
                state.gps = message; state.gps_time = time.time()


def send_udp(port, payload, repeats=1):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    encoded = json.dumps(payload).encode("utf-8")
    for _ in range(repeats):
        sock.sendto(encoded, ("127.0.0.1", port)); time.sleep(0.02)
    sock.close()


def process_output(state, process, transcript_path=None):
    assert process.stdout is not None
    # 2026-12-11: the active dashboard already knows the run's log directory.
    transcript = transcript_path.open('a', encoding='utf-8', buffering=1) if transcript_path else None
    try:
        for line in process.stdout:
            clean_line = line.rstrip()
            if clean_line.startswith("RUN_TRANSCRIPT: ") and transcript is None:
                candidate = Path(clean_line.removeprefix("RUN_TRANSCRIPT: ")).resolve()
                allowed_root = Path("/home/al/field_logs").resolve()
                if candidate.is_relative_to(allowed_root) and candidate.parent.is_dir():
                    transcript = candidate.open("a", encoding="utf-8", buffering=1)
            if transcript is not None:
                transcript.write(clean_line + "\n")
            with state.lock: state.output.append(clean_line)
    finally:
        if transcript is not None:
            transcript.close()


def process_waiter(state, process):
    code = process.wait()
    with state.lock:
        if code == 0:
            state.process_state = "COMPLETED"
        elif code == 130:
            state.process_state = "STOPPED"
        else:
            state.process_state = "FAILED"
        state.output.append(f"Mission launcher exited with status {code}.")
        state.process = None


def safe_to_start(state):
    snap = state.snapshot()
    if snap["bridge_age_s"] is None or snap["bridge_age_s"] > 1.0:
        return False, "No fresh Teensy status; keep tractor01 services running"
    steering = snap["bridge"].get("steering", {})
    transmission = snap["bridge"].get("transmission", {})
    try:
        steering_mode = int(steering.get("mode", -1))
        transmission_mode = int(transmission.get("mode", -1))
    except (TypeError, ValueError):
        return False, "Teensy mode telemetry is incomplete"
    if steering_mode != 2 or transmission_mode != 2:
        return False, "Put the handheld in Pause before starting"
    if steering.get("state") != "PAUSE":
        return False, f"Steering state is {steering.get('state')!r}, not PAUSE"
    if snap["gps_age_s"] is None or snap["gps_age_s"] > 1.0:
        return False, "No fresh GPS/heading status; keep rtcm-server running"
    gps = snap["gps"]
    if gps.get("fix_quality") != "RTK Fixed":
        return False, f"Position is {gps.get('fix_quality')!r}, not RTK Fixed"
    if gps.get("headValid") is not True or str(gps.get("carrier", "")).lower() != "fixed":
        return False, "Heading is not a valid fixed-carrier solution"
    try:
        baseline = float(gps["relpos_length_m"])
        accuracy = float(gps["relpos_heading_accuracy_deg"])
    except (KeyError, TypeError, ValueError):
        return False, "Heading baseline or accuracy is missing"
    if not math.isfinite(baseline) or not 0.80 <= baseline <= 1.30:
        return False, f"Heading baseline {baseline:.3f} m is outside 0.80-1.30 m"
    if not math.isfinite(accuracy) or accuracy > 1.0:
        return False, f"Heading accuracy {accuracy:.3f} degrees exceeds 1.0 degree"
    return True, ""


def start_mission(state):
    ok, reason = safe_to_start(state)
    if not ok: raise RuntimeError(reason)
    with state.lock:
        if state.process is not None: raise RuntimeError("A mission is already active")
        state.controller = {}; state.controller_time = 0.0; state.output.clear()
        state.process_state = "STARTING"
        process = subprocess.Popen(
            ["bash", str(LAUNCHER), "--dashboard"], cwd=str(REPO),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            bufsize=1, start_new_session=True,
        )
        state.process = process
    threading.Thread(target=process_output, args=(state, process), daemon=True).start()
    threading.Thread(target=process_waiter, args=(state, process), daemon=True).start()


def pause_mission(state):
    snap = state.snapshot()
    with state.lock:
        if state.process is None: raise RuntimeError("No mission is active")
    if snap["controller_age_s"] is None or snap["controller_age_s"] > 1.0:
        raise RuntimeError("Controller telemetry is not live; use the handheld Pause")
    send_udp(CONTROL_PORT, {"command": "pause"}, repeats=3)
    send_udp(CMD_VEL_PORT, {"linear_x": 0.0, "angular_z": 0.0, "timestamp": time.time()}, repeats=5)
    with state.lock: state.process_state = "PAUSED"


def clear_pause(state):
    snap = state.snapshot()
    with state.lock:
        if state.process is None: raise RuntimeError("No mission is active")
    if snap["controller_age_s"] is None or snap["controller_age_s"] > 1.0:
        raise RuntimeError("Controller telemetry is not live; retain the handheld Pause")
    if snap["controller"].get("software_paused") is not True:
        raise RuntimeError("No dashboard software Pause is active")
    ok, reason = safe_to_start(state)
    if not ok:
        raise RuntimeError(f"Cannot clear software Pause: {reason}")
    send_udp(CONTROL_PORT, {"command": "resume"}, repeats=3)
    with state.lock: state.process_state = "WAITING"


def load_mission_payload():
    rows = [list(map(float, line.split())) for line in MISSION.read_text().splitlines()]
    lat0, lon0 = rows[0][0], rows[0][1]
    lon_scale = 111_320.0 * math.cos(math.radians(lat0))
    path = [{"x": (row[1] - lon0) * lon_scale, "y": (row[0] - lat0) * 110_540.0,
             "speed": row[4], "lookahead": row[3]} for row in rows]
    with AUDIT.open(newline="", encoding="utf-8-sig") as handle:
        phases = [row.get("phase", "") for row in csv.DictReader(handle)]
    return {
        "path": path,
        "phases": phases,
        "waypoints": len(path),
        "origin_lat": lat0,
        "origin_lon": lon0,
        "lon_scale": lon_scale,
        "lat_scale": 110_540.0,
        "start_heading_deg": (90.0 - math.degrees(rows[0][2])) % 360.0,
    }


def handler_factory(state, token, mission_payload):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def authorized(self):
            query_key = parse_qs(urlparse(self.path).query).get("key", [""])[0]
            return secrets.compare_digest(self.headers.get("X-Operator-Key", "") or query_key, token)

        def send_json(self, value, status=200):
            data = json.dumps(json_safe(value), allow_nan=False).encode("utf-8")
            self.send_response(status); self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store"); self.send_header("Content-Length", str(len(data)))
            self.end_headers(); self.wfile.write(data)

        def do_GET(self):
            path = urlparse(self.path).path
            if path == "/":
                data = HTML.encode("utf-8"); self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data); return
            if path == "/messages":
                data = MESSAGES_HTML.encode("utf-8"); self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data); return
            if not self.authorized(): self.send_json({"error": "Invalid operator key"}, 403); return
            if path == "/api/state": self.send_json(state.snapshot()); return
            if path == "/api/mission": self.send_json(mission_payload); return
            self.send_json({"error": "Not found"}, 404)

        def do_POST(self):
            if not self.authorized(): self.send_json({"error": "Invalid operator key"}, 403); return
            length = int(self.headers.get("Content-Length", "0")); body = self.rfile.read(length)
            try: payload = json.loads(body or b"{}")
            except ValueError: self.send_json({"error": "Invalid JSON"}, 400); return
            path = urlparse(self.path).path
            try:
                if path == "/api/start":
                    if payload.get("confirmation") != EXPECTED_CONFIRMATION:
                        raise RuntimeError("Start confirmation was not accepted")
                    start_mission(state)
                elif path == "/api/pause": pause_mission(state)
                elif path == "/api/clear-pause": clear_pause(state)
                else: self.send_json({"error": "Not found"}, 404); return
            except RuntimeError as exc: self.send_json({"error": str(exc)}, 409); return
            self.send_json({"ok": True})
    return Handler


def discover_lan_addresses(preferred_client_ip=PREFERRED_LAN_CLIENT_IP):
    """Return usable tractor LAN addresses, preferring the route to the laptop."""
    candidates = []
    preferred_source = None
    try:
        route = subprocess.run(
            ["ip", "-4", "route", "get", preferred_client_ip],
            capture_output=True,
            text=True,
            timeout=2,
            check=False,
        )
        match = re.search(r"\bsrc\s+(\d+(?:\.\d+){3})\b", route.stdout)
        if match:
            preferred_source = match.group(1)
    except (OSError, subprocess.SubprocessError):
        pass

    try:
        addresses = subprocess.run(
            ["ip", "-4", "-o", "addr", "show", "scope", "global"],
            capture_output=True,
            text=True,
            timeout=2,
            check=False,
        )
        for line in addresses.stdout.splitlines():
            match = re.search(r"^\d+:\s+([^\s:]+).*\binet\s+(\d+(?:\.\d+){3})/", line)
            if not match:
                continue
            interface, address = match.groups()
            if interface.startswith(("docker", "br-", "veth", "zt")):
                continue
            parsed = ipaddress.ip_address(address)
            if (
                parsed.is_private
                and not parsed.is_loopback
                and not parsed.is_link_local
                and address != TRACTOR_ZEROTIER_IP
            ):
                candidates.append(address)
    except (OSError, subprocess.SubprocessError):
        pass

    if preferred_source and preferred_source not in candidates:
        try:
            parsed_source = ipaddress.ip_address(preferred_source)
            if parsed_source.is_private and preferred_source != TRACTOR_ZEROTIER_IP:
                candidates.append(preferred_source)
        except ValueError:
            pass
    return sorted(
        set(candidates),
        key=lambda address: (address != preferred_source, ipaddress.ip_address(address)),
    )


def notify_dashboard_url(dashboard_url):
    """Send the temporary operator URL to the configured ntfy topic."""
    message = (
        "Open the Tractor01 mission dashboard. Keep the handheld available; "
        "this temporary link includes the operator key.\n\n"
        f"{dashboard_url}"
    )
    request = urllib_request.Request(
        NTFY_TOPIC_URL,
        data=message.encode("utf-8"),
        headers={
            "Title": "Tractor01 dashboard ready",
            "Click": dashboard_url,
            "Tags": "tractor",
        },
        method="POST",
    )
    try:
        with urllib_request.urlopen(request, timeout=5) as response:
            if not 200 <= response.status < 300:
                raise RuntimeError(f"ntfy returned HTTP {response.status}")
        print(f"ntfy: dashboard link sent to {NTFY_TOPIC_URL}")
    except (urllib_error.URLError, OSError, RuntimeError) as exc:
        print(f"WARNING: could not send dashboard link to ntfy: {exc}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8088)
    args = parser.parse_args()
    for required in (MISSION, AUDIT, LAUNCHER):
        if not required.is_file(): raise SystemExit(f"Required file not found: {required}")
    token = secrets.token_urlsafe(18)
    state = MissionState()
    threading.Thread(target=udp_listener, args=(state, TELEMETRY_PORT, "controller"), daemon=True).start()
    threading.Thread(target=udp_listener, args=(state, STATUS_PORT, "bridge"), daemon=True).start()
    threading.Thread(target=udp_listener, args=(state, GPS_DASHBOARD_PORT, "gps"), daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.port), handler_factory(state, token, load_mission_payload()))
    zerotier_url = f"http://{TRACTOR_ZEROTIER_IP}:{args.port}/?key={token}"
    lan_urls = [
        f"http://{address}:{args.port}/?key={token}"
        for address in discover_lan_addresses()
    ]
    print("Tractor01 mission dashboard")
    print(f"ZeroTier: {zerotier_url}")
    if lan_urls:
        print(f"Local:             {lan_urls[0]}")
        for local_url in lan_urls[1:]:
            print(f"Local (other):     {local_url}")
    else:
        print("WARNING: no tractor LAN address was discovered")
    print(f"Hostname: http://raspberrypi:{args.port}/?key={token}")
    notify_dashboard_url(zerotier_url)
    print("Keep this terminal open. Press Ctrl+C to close the dashboard safely.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nClosing dashboard and stopping any active mission...")
    finally:
        with state.lock: process = state.process
        if process is not None:
            try: pause_mission(state)
            except RuntimeError: pass
            try: os.killpg(process.pid, signal.SIGINT)
            except (OSError, ProcessLookupError): pass
            print("Waiting for mission shutdown and evidence collection to finish...")
            try:
                process.wait()
            except KeyboardInterrupt:
                print("Evidence collection wait interrupted; verify collection manually.")
        server.server_close()


if __name__ == "__main__":
    main()
