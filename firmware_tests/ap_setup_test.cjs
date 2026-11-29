// Execute the actual minimal setup HTML script, with an isolated browser mock.
const assert=require('node:assert/strict');const fs=require('node:fs');const vm=require('node:vm');const path=require('node:path');
const source=fs.readFileSync(path.join(__dirname,'../ESP32-MAIN-FINAL/PREVENTA_ESP32_Main/PREVENTA_ESP32_Main.ino'),'utf8');
const html=[...source.matchAll(/R"HTML\(([\s\S]*?)\)HTML"/g)].map(x=>x[1]).join('');
const script=html.split('<script>')[1].split('</script>')[0];
for(const route of ['/api/tier','/api/relay','/api/sms','/api/pairing','/api/capture']) assert(!source.includes('webServer.on("'+route+'"'));
assert(html.includes('Current (A RMS)'));assert(!html.includes('Pairing code'));
const elements=new Map();function el(id){if(!elements.has(id))elements.set(id,{textContent:'',disabled:false,value:'',type:'',dataset:{},replaceChildren(...children){this.children=children}});return elements.get(id)}
const buttons=['/api/calibrate/baseline','/api/acs712/zero?no_load=1','/api/camera/recalibrate'].map(p=>({dataset:{path:p},disabled:false}));
const calls=[];const ctx={document:{getElementById:el,querySelectorAll:()=>buttons},Option:function(text,value){this.text=text;this.value=value},confirm:()=>true,URLSearchParams,FormData:class{},setInterval(){},setTimeout(){},fetch:async(url,options)=>{calls.push({url,options});return{ok:true,json:async()=>url==='/api/networks'?{networks:[{ssid:'Home & Wi-Fi',rssi:-48}]}:url==='/api/status'?{temp:28,hum:60,gas:8,current:.02,tier:0,camera:'online',wifi_connected:true,wifi_ssid:'Home',baseline_samples:30}:{message:'Calibration accepted'}}}};
vm.createContext(ctx);vm.runInContext(script,ctx);
(async()=>{await new Promise(r=>setImmediate(r));assert.equal(el('current').textContent,'0.02');assert.equal(el('nearby').children[1].value,'Home & Wi-Fi');await buttons[1].onclick();const post=calls.find(c=>c.url.includes('/zero'));assert.equal(post.options.method,'POST');assert.equal(post.options.headers['X-Preventa-Setup'],'1');assert.equal(el('cal_status').textContent,'Calibration accepted');assert(buttons.every(b=>!b.disabled));console.log('Minimal AP actions, live telemetry, network labels and calibration: passed.');})().catch(e=>{console.error(e);process.exit(1)});
