const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const path=require('node:path');
const source=fs.readFileSync(path.join(__dirname,'../static/app.js'),'utf8');
const context={};vm.createContext(context);
vm.runInContext(source.slice(0,source.indexOf('const $ =')),context);
const {sampleByInterval,sampleCsv}=context;
const rows=Array.from({length:31},(_,i)=>({t:i/10,error:i===1?25:5}));
const original=JSON.stringify(rows);
assert.equal(sampleByInterval(rows,0,r=>r.t),rows);
for(const ms of [200,500,1000]){
 const sampled=sampleByInterval(rows,ms,r=>r.t);
 assert.equal(sampled.length,Math.floor(3000/ms)+1);
 assert.equal(sampled[0],rows[0]);
 assert(sampled.every(r=>rows.includes(r)));
}
assert.equal(JSON.stringify(rows),original); // The full record and its spike survive.
assert.equal(rows.filter(r=>Math.abs(r.error)>15).length,1);
assert.throws(()=>sampleByInterval(rows,50,r=>r.t));
const csv='received_at,sample_index,plot_time_s,tracking_error,bias_deg\r\n'+
 rows.map((r,i)=>`2026-09-19T00:00:00Z,${i+1},${r.t.toFixed(6)},${r.error},`).join('\r\n')+'\r\n';
const result=sampleCsv(csv,500).trimEnd().split('\r\n');
assert.equal(result.length,8);
assert(result[0].endsWith(',export_interval_ms'));
assert(result[1].endsWith(',5,,500')); // Preserve legacy missing values.
assert.deepEqual(result.slice(1).map(r=>Number(r.split(',')[2])),[0,.5,1,1.5,2,2.5,3]);
assert.equal(sampleCsv(csv,0),csv);
assert.throws(()=>sampleCsv('sample_index\n1\n',500));
assert.throws(()=>sampleCsv('plot_time_s\ninvalid\n',500));
// No interpolation across gaps, and timestamps slightly below a bin boundary
// remain in their real bin; an exact boundary starts a new one.
assert.deepEqual(Array.from(sampleByInterval([0,.199,.2,.399,.4,4],200,t=>t)),[0,.2,.4,4]);
console.log('PASS: time-based display/CSV sampling, full source preservation, gaps and metadata');
