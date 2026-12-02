/* 2026-12-02: offline playback, isometry, pan and diagnostic data checks. */
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const html=fs.readFileSync(process.argv[2],'utf8'),script=html.split('<script>')[1].split('</script>')[0];
const nodes=new Map(),frames=[],calls={stroke:0,arc:0};
const context=new Proxy({}, {get(t,k){if(k==='stroke')return ()=>calls.stroke++;if(k==='arc')return ()=>calls.arc++;return t[k]??(()=>{});},set(t,k,v){t[k]=v;return true;}});
function element(id){if(!nodes.has(id))nodes.set(id,{id,width:1100,height:id==='chart'?210:740,value:id==='window'?'approach':id==='rate'?'10':'0',checked:['labels','radii'].includes(id),style:{},children:[],textContent:'',innerHTML:'',listeners:{},getContext:()=>context,appendChild(x){this.children.push(x);},addEventListener(k,f){this.listeners[k]=f;},getBoundingClientRect:()=>({left:0,top:0,width:1100,height:id==='chart'?210:740}),click(){this.onclick?.();}});return nodes.get(id);}
const sandbox={console,document:{getElementById:element,createElement:()=>({click(){}})},requestAnimationFrame:f=>frames.push(f),Blob:class{},URL:{createObjectURL:()=> 'blob:test',revokeObjectURL(){}},setTimeout:f=>f()};
vm.createContext(sandbox);new vm.Script(script).runInContext(sandbox,{timeout:20000});const evaluate=s=>vm.runInContext(s,sandbox,{timeout:20000});
assert.equal(element('map')._scaleX,element('map')._scaleY);assert.ok(calls.arc>0);assert.ok(calls.stroke>0);
assert.ok(evaluate('D.cusp.angle_deg===180 && D.cusp.speed===1'));
assert.ok(evaluate('D.retracePairs.length===61'));
assert.ok(evaluate('D.fittedArc.radius>1.99 && D.fittedArc.radius<2.01'));
assert.ok(evaluate('S.some(s=>s.requiredRadius<.15 && s.actual==="AUTO_MPS")'));
assert.ok(evaluate('S.some(s=>s.targetForward<0 && s.actual==="AUTO_MPS")'));
assert.ok(element('facts').innerHTML.includes('Active target file waypoint'));
const scale=element('map')._scaleX;element('zoomIn').click();assert.ok(element('map')._scaleX>scale);assert.equal(element('map')._scaleX,element('map')._scaleY);element('resetView').click();
element('map').listeners.pointerdown({clientX:500,clientY:350,pointerId:1});element('map').listeners.pointermove({clientX:540,clientY:370});element('map').listeners.pointerup({});assert.ok(evaluate('pan.x!==0 && pan.y!==0'));element('resetView').click();
let tick=0;for(const rate of [1,5,10]){element('before').click();frames.length=0;element('rate').value=String(rate);const start=evaluate('S[index].epoch');element('play').click();frames.shift()(tick);frames.shift()(tick+1000);tick+=2000;const elapsed=evaluate('S[index].epoch')-start;assert.ok(Math.abs(elapsed-rate)<.25,[rate,elapsed]);element('play').click();}
element('resume').click();assert.equal(element('window').value,'recovery');assert.ok(evaluate('S[index].time.includes("12:59:45")'));
element('events').value=String(evaluate('D.events.length-1'));element('events').onchange();assert.equal(element('window').value,'all');
element('follow').checked=true;element('follow').onchange();element('chart').listeners.click({clientX:500});
element('question').value='Is this target behind the tractor?';element('addQuestion').click();assert.equal(evaluate('notes.length'),1);element('downloadQuestions').click();
element('restart').click();assert.equal(evaluate('index'),0);
console.log(JSON.stringify({status:'PASS',samples:evaluate('S.length'),events:evaluate('D.events.length'),isometry:true,playback_rates:[1,5,10],controls:['scrub','events','approach/recovery','zoom','pan','follow','chart seek','notes/download'],calls},null,2));
