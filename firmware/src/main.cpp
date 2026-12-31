// casa-grind-sensor: reads the grind setting and sends it to Decaid on M5Stack AtomS3R-CAM (GC0308)
// Generated with Claude (claude-opus-5-6), 2026-12-31 20:35 JST, updated 2027-01-01
// License: MIT
//
//   http://casagrind.local/              viewer
//   http://casagrind.local/capture.pgm   uncompressed still (what the reader sees)
//   http://casagrind.local/capture.jpg   JPEG still
//   http://casagrind.local/status        brightness, clipping, signal strength, version (JSON)
//   http://casagrind.local/set?target=N  auto-exposure target (smaller = darker)
//   http://casagrind.local/set?lock=1    freeze the exposure / 0 = back to auto
//   http://casagrind.local/reading       grind setting (JSON)
//   http://casagrind.local/view          data for the "machine's eye" display (JSON)
//   http://casagrind.local/set?true=8.8  calibrate: the dial currently reads 8.8
//   http://casagrind.local/set?find=1    search for the tape again
//   http://casagrind.local/set?reset=1   clear the calibration (camera moved to another side, or mark replaced)
//   http://casagrind.local/set?dir=cw    numbers grow when turned clockwise seen from above / ccw = counterclockwise. Also clears the calibration
//   http://casagrind.local/set?decaid=IP IP of the tablet running Decaid (empty = stop sending)
//   POST /update                         firmware update (used by ota.sh)
// Mount with the USB port facing down. Home LAN only: there is no authentication, so never expose it to the internet.
#include <Arduino.h>
#include <algorithm>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <Update.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <mbedtls/md.h>
#include "ringread.h"
#include "secrets.h"
#ifndef DECAID_HOST
#define DECAID_HOST ""          // can be set in secrets.h; a value saved on the page takes priority
#endif

#define FW_VERSION "0.1.0"
static const char *HOST = "casagrind";
static const int PIN_CAM_POWER_N = 18;  // LOW powers the camera and the LED
static esp_err_t camErr = ESP_FAIL;
static int aeTarget = 32;
static bool aeLocked = false;
static Preferences prefs;

static ringread::Reader reader;
static ringread::Geom geom = {};
static uint8_t *work = nullptr;          // image used for reading
struct Reading { bool ok; float value, raw, spread; const char *reason; float score, mark, rms; int edges; uint32_t at; float mx, my0, my1, ms; };
static Reading reading = {false, 0, 0, 0, "Starting", 0, 0, 0, 0, 0, 0, 0, 0, 0};
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static bool calibrated = false;            // has the dial been calibrated?
static const char *offKey() { return reader.tapeKind == 2 ? "zero2" : "zero1"; }
static volatile int dirSign = GRINDER_SIGN;  // 1: numbers grow clockwise seen from above, -1: counterclockwise
static volatile bool dropHist = false;       // calibration changed: drop the buffered readings
static volatile uint32_t calAt = 0;          // when the calibration or direction last changed
static float offsetCal = 0, rollCx = 0, rollR = 0;
static bool rollSet = false;
static volatile bool wantFind = true, resetRoll = false;
// Data for the "machine's eye" display. When nothing can be read, holds the most plausible position
struct View { ringread::Geom g; int k; uint8_t raw[ringread::NS], norm[ringread::NS], want[ringread::NS]; bool ok; float score, mx, my0, my1; int findMs; const char *stage; };
static View view = {{}, -1, {}, {}, {}, false, 0, 0, 0, 0, 0, "Starting"};
static volatile bool updating = false, manual = false;   // the camera is off limits during OTA

// The sensor output is mirrored, so flip every row back
static camera_fb_t *grab() {
  camera_fb_t *fb = camErr == ESP_OK && !updating ? esp_camera_fb_get() : nullptr;
  if (!fb) return nullptr;
  if (fb->len < fb->width * fb->height) { esp_camera_fb_return(fb); return nullptr; }
  for (size_t y = 0; y < fb->height; y++) {
    uint8_t *a = fb->buf + y * fb->width, *b = a + fb->width - 1;
    while (a < b) { uint8_t t = *a; *a++ = *b; *b-- = t; }
  }
  return fb;
}

static esp_err_t cameraBegin() {
  pinMode(PIN_CAM_POWER_N, OUTPUT);
  digitalWrite(PIN_CAM_POWER_N, LOW);
  delay(500);
  camera_config_t c = {};
  c.pin_pwdn = -1;  c.pin_reset = -1;
  c.pin_xclk = 21;  c.pin_sccb_sda = 12; c.pin_sccb_scl = 9;
  c.pin_d0 = 3;  c.pin_d1 = 42; c.pin_d2 = 46; c.pin_d3 = 48;
  c.pin_d4 = 4;  c.pin_d5 = 17; c.pin_d6 = 11; c.pin_d7 = 13;
  c.pin_vsync = 10; c.pin_href = 14; c.pin_pclk = 40;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer = LEDC_TIMER_0; c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_GRAYSCALE;   // brightness is all the reader needs
  c.frame_size = FRAMESIZE_VGA;
  c.fb_count = 3;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  return esp_camera_init(&c);
}

// GC0308 page 0: 0x22[0] = auto exposure, 0xd3 = brightness target (same registers as the esp32-camera driver)
static void applyExposure() {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return;
  s->set_reg(s, 0xfe, 0xff, 0x00);
  s->set_reg(s, 0xd3, 0xff, aeTarget);
  s->set_reg(s, 0x22, 0x01, aeLocked ? 0x00 : 0x01);
}

// Wait until frames in use are returned, then stop the camera (for updates)
__attribute__((unused)) static void stopCamera() {
  updating = true;
  delay(800);
  if (camErr == ESP_OK) { esp_camera_deinit(); camErr = ESP_ERR_INVALID_STATE; }
}

static esp_err_t fail(httpd_req_t *r, const char *msg) {
  httpd_resp_set_status(r, "503 Service Unavailable");
  return httpd_resp_sendstr(r, msg);
}

static const char PAGE[] = R"HTML(<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width"><meta name="generator" content="Claude (claude-opus-5-6), 2027-01-01">
<title>Casa grind sensor</title><style>
body{font:16px system-ui;margin:16px;max-width:700px;background:#fff;color:#222}
#v{position:relative;max-width:640px}#v img{width:100%;display:block;background:#ddd;aspect-ratio:4/3}
#v i{position:absolute;background:#e33a}#h{left:0;right:0;top:50%;height:1px}#c{top:0;bottom:0;left:50%;width:1px}
p{margin:12px 0}button,a{font-size:16px;margin-right:12px}input{width:260px;vertical-align:middle}</style>
<h1 style="font-size:20px">Casa grind sensor</h1><div id="v"><img id="m" alt="camera"><i id="h"></i><i id="c"></i></div>
<p id="g" style="font-size:72px;font-weight:700;margin:8px 0;line-height:1">--</p><p id="w">Starting…</p><p id="s">Connecting…</p>
<details id="e" open><summary style="font-weight:700;cursor:pointer">Machine's eye</summary>
<p id="es" style="font-size:18px;font-weight:700">--</p>
<canvas id="ec" width="640" height="480" style="width:100%;max-width:640px;background:#ddd"></canvas>
<p><label><input id="eb" type="checkbox" checked style="width:auto"> Show in black and white</label></p>
<canvas id="el" width="640" height="120" style="width:100%;max-width:640px"></canvas>
<p style="font-size:14px">Top to bottom: brightness seen by the camera / black and white as judged / the expected stripes. Red marks a mismatch. The blue dashed line is the camera height; line the tape up with it and the stripes look level.</p>
<p id="et"></p></details>
<p><label>Brightness target <input id="t" type="range" min="16" max="144" value="72"> <b id="n">72</b></label></p>
<p><label><input id="l" type="checkbox" style="width:auto"> Lock exposure</label></p>
<p><label>Value on the dial <input id="tv" type="number" step="0.1" min="0" style="width:80px"></label> <button id="tb">Calibrate to this value</button><button id="fb">Find the tape again</button></p>
<details><summary style="font-weight:700;cursor:pointer">Camera position and direction</summary>
<p>The camera can sit at the side or behind the grinder. Clear the calibration first, move the camera, put a mark on the fixed body where the camera can see it, then calibrate to the current dial value.</p>
<p><button id="rb">Clear calibration (camera or mark moved)</button></p>
<p>Seen from above, which way makes the number larger (usually coarser)? Changing this clears the calibration.<br>
<label><input type="radio" name="dr" id="cw" style="width:auto"> clockwise</label> <label><input type="radio" name="dr" id="ccw" style="width:auto"> counterclockwise (Lagom Casa)</label></p><p id="dw"></p></details>
<p><label>IP of the Decaid tablet <input id="dh" type="text" inputmode="decimal" style="width:150px"></label> <button id="db">Save</button><br>Decaid: <span id="dm">--</span></p>
<p><button id="r">Reconnect video</button><a href="/capture.pgm" download="casa.pgm">Save still (PGM)</a><a href="/capture.jpg" download="casa.jpg">JPEG</a></p>
<p style="font-size:14px"><span id="vr"></span> <a href="?lang=en">English</a><a href="?lang=ja">日本語</a></p>
<script>
// English by default. The links at the bottom switch the language, and this browser remembers the choice. The board itself only sends English
let lang=new URLSearchParams(location.search).get('lang');try{if(lang)localStorage.setItem('lang',lang);else lang=localStorage.getItem('lang')}catch(e){}
const ja=lang==='ja',J={"Casa grind sensor":"Casa 挽き目センサー",
"Starting…":"準備中…",
"Connecting…":"接続中…",
"Machine's eye":"機械の目",
"Show in black and white":"白黒にして見る",
"Top to bottom: brightness seen by the camera / black and white as judged / the expected stripes. Red marks a mismatch. The blue dashed line is the camera height; line the tape up with it and the stripes look level.":"上から、カメラの明るさ／機械が判断した白黒／正しい縞。赤は食い違っている所。青い点線はカメラの高さで、帯をここに合わせると縞が水平に写る。",
"Brightness target":"明るさの目標",
"Lock exposure":"露出を固定する",
"Value on the dial":"本体の目盛り",
"Calibrate to this value":"この値に合わせる",
"Find the tape again":"位置を探し直す",
"Camera position and direction":"カメラの置き場所と回転の向き",
"The camera can sit at the side or behind the grinder. Clear the calibration first, move the camera, put a mark on the fixed body where the camera can see it, then calibrate to the current dial value.":"カメラは正面でなくても、横や裏に置けます。先に「登録を消す」を押してからカメラを移し、その場所から見える本体側に目印の線を貼って、今の目盛りを登録し直してください。",
"Clear calibration (camera or mark moved)":"登録を消す（カメラや目印の場所を変えた）",
"Seen from above, which way makes the number larger (usually coarser)? Changing this clears the calibration.":"上から見て、どちらに回すと数字が大きくなりますか（ふつうは粗くなる向き）。変えると登録も消えます。",
"clockwise":"時計回り",
"counterclockwise (Lagom Casa)":"反時計回り（Lagom Casa）",
"IP of the Decaid tablet":"Decaid のタブレットの IP",
"Save":"保存",
"Reconnect video":"映像を再接続",
"Save still (PGM)":"静止画を保存 (PGM)",
"Could not send":"送信できませんでした",
"Not calibrated yet. Enter the current dial value below and press Calibrate to this value":"本体の目盛りがまだ登録されていません。下の欄に今の目盛りを入れて「この値に合わせる」を押してください",
"No response from the board":"ボードから応答がありません",
"Could not get an image":"画像を取得できません",
"Starting":"起動中",
"Not set":"未設定",
"Readings have stopped":"更新が止まっています",
"Waiting for calibration":"目盛りの登録を待っています",
"Calibration cleared. Once it reads again, enter the current dial value":"登録を消しました。読み取れたら、今の本体の目盛りを登録してください",
"Already set to this direction":"この向きに設定済みです",
"Direction changed. Enter the current dial value again":"向きを変えました。今の本体の目盛りを登録し直してください",
"Enter only an IP address or a .local name":"IP アドレスか .local の名前だけを入れてください",
"Saved":"保存しました",
"Sending stopped":"送信を止めました",
"Enter the number on the dial":"本体の目盛りの数字を入れてください",
"Not calibrated: nothing can be read right now":"今は読み取れていないので、登録しませんでした",
"Wait 2 seconds and press again":"2秒ほど待ってから、もう一度押してください",
"The direction seems to be reversed. Change it under Camera position and direction, then calibrate again":"回転の向きの設定が逆のようです。下の「カメラの置き場所と回転の向き」で変えて、登録し直してください",
"Too far from the last calibration. Check the dial and the image. If you moved the camera or the mark, clear the calibration first":"前回の登録から大きくずれています。目盛りと写りを確認してください。カメラや目印の場所を変えたときは、先に「登録を消す」を押してください",
"Calibrated. Turn the dial a little and check that the value moves the same way":"登録しました。少し回して、表示が本体の目盛りと同じ向きに動くか確かめてください",
"Calibrated":"登録しました",
"No image from the camera":"カメラの画像を取得できません",
"Searching the whole image":"画面全体を探しています",
"Searching nearby":"近くを探しています",
"Tape not found":"帯が見つかりません",
"Reading":"読めています",
"Checking":"確かめています",
"Waiting for a stable setting":"挽き目が決まるのを待っています",
"Part of the tape is outside the image":"帯の左右が画面に入っていません",
"Cannot read the tape":"帯を読み取れません",
"The stripes do not line up":"縞の位置が合いません",
"Mark not found":"目印の線が見つかりません",
"left":"左",
"center":"中央",
"right":"右",
"$: low contrast (shadow, too dark, or glare)":"$の白黒の差が小さい（影、暗い、またはテカリ）",
"$: harder to see than the rest":"$が他より見えにくい",
"$: overexposed":"$が白飛びしている",
"raise the camera a little to level the stripes":"カメラを少し上げると、縞が水平に近づく",
"lower the camera a little to level the stripes":"カメラを少し下げると、縞が水平に近づく",
"Tape not found yet. Move the camera or the light until the stripes are clearly separated in the black-and-white image":"帯がまだ見つかっていません。白黒の画像で、縞がはっきり分かれて見えるように、カメラか照明を動かしてください",
"Sent $":"$ を送信済み",
"No connection ($)":"つながりません ($)",
"Rejected ($)":"受け付けられませんでした ($)",
"spread $":"ばらつき $",
"tape $":"帯 $",
"mark $":"線 $",
"stripes $":"縞 $",
"clipped $%":"白飛び $%",
"black $%":"黒つぶれ $%",
"mean $":"平均 $",
"signal $ dBm":"電波 $ dBm",
"last search $ s":"前回の探索 $秒",
"match $ (0.80 to pass)":"一致度 $（0.80以上で合格）",
"mismatch $%":"食い違い $%",
"contrast: $":"白黒の差 $"};
const T=(s,v)=>((ja&&J[s])||s).replace('$',()=>v??'$');
const B=s=>{if(!ja)return s;if(J[s])return J[s];const m=s.match(/^(Sent )(.+)$/)||s.match(/^(No connection \(|Rejected \()(.+)\)$/);return m?T(m[1]+'$'+(m[1].endsWith('(')?')':''),m[2]):s};
if(ja){document.documentElement.lang='ja';document.title=J[document.title];const w=document.createTreeWalker(document.body,4);let n;while(n=w.nextNode()){const k=n.data.trim();if(J[k])n.data=n.data.replace(k,()=>J[k])}}
const $=i=>document.getElementById(i),go=()=>$('m').src='http://'+location.hostname+':81/stream?'+Date.now();
let first=true;go();$('r').onclick=go;
const set=q=>fetch('/set?'+q).catch(()=>{});
$('t').oninput=e=>$('n').textContent=e.target.value;$('t').onchange=e=>set('target='+e.target.value);
$('l').onchange=e=>set('lock='+(e.target.checked?1:0));
$('fb').onclick=()=>set('find=1');
$('tb').onclick=async()=>{const v=$('tv').value;if(v==='')return;const r=await fetch('/set?true='+encodeURIComponent(v)).catch(()=>null);$('w').textContent=r?B(await r.text()):T('Could not send')};
const st=async q=>{const r=await fetch('/set?'+q).catch(()=>null);$('dw').textContent=r?B(await r.text()):T('Could not send')};
$('rb').onclick=()=>st('reset=1');$('cw').onchange=()=>st('dir=cw');$('ccw').onchange=()=>st('dir=ccw');
$('db').onclick=async()=>{const r=await fetch('/set?decaid='+encodeURIComponent($('dh').value.trim())).catch(()=>null);$('dm').textContent=r?B(await r.text()):T('Could not send')};
async function rd(){try{const j=await(await fetch('/reading')).json();$('g').textContent=j.ok?j.setting.toFixed(2):'--';
$('w').textContent=j.ok?[T('spread $',j.spread.toFixed(3)),T('tape $',j.score.toFixed(2)),T('mark $',j.mark.toFixed(2)),T('stripes $',j.edges)].join(' / '):B(j.reason);if(j.ok&&!j.calibrated)$('w').textContent=T('Not calibrated yet. Enter the current dial value below and press Calibrate to this value')}
catch(e){$('g').textContent='--'}setTimeout(rd,1000)}rd();
async function tick(){try{const j=await(await fetch('/status')).json();
if(first){$('t').value=j.target;$('n').textContent=j.target;$('l').checked=j.locked;$('dh').value=j.decaid_host;$(j.dir).checked=true;first=false}
$('dm').textContent=B(j.decaid);$('vr').textContent='v'+j.version;$('s').textContent=[T('clipped $%',j.white),T('black $%',j.black),T('mean $',j.mean),T('signal $ dBm',j.rssi)].join(' / ')}
catch(e){$('s').textContent=T('No response from the board')}setTimeout(tick,2000)}tick();
// Machine's eye: the camera image in black and white, overlaid with where it reads and what it decided
const hx=s=>s.match(/../g).map(x=>parseInt(x,16));
function bw(d,w,h){const S=new Float64Array((w+1)*(h+1)),r=70;       // darker than its surroundings = black
for(let y=0;y<h;y++){let a=0;for(let x=0;x<w;x++){a+=d[4*(y*w+x)];S[(y+1)*(w+1)+x+1]=S[y*(w+1)+x+1]+a}}
const o=new Uint8Array(w*h);for(let y=0;y<h;y++)for(let x=0;x<w;x++){const l=Math.max(0,x-r),R=Math.min(w,x+r+1),t=Math.max(0,y-6),b=Math.min(h,y+7);
const m=(S[b*(w+1)+R]-S[t*(w+1)+R]-S[b*(w+1)+l]+S[t*(w+1)+l])/((R-l)*(b-t));o[y*w+x]=d[4*(y*w+x)]<m*.85-1?0:255}return o}
async function eye(){if($('e').open&&!document.hidden)try{const v=await(await fetch('/view')).json(),im=new Image();
im.src='/capture.jpg?'+Date.now();await im.decode();const x=$('ec').getContext('2d',{willReadFrequently:true}),W=640,H=480;x.drawImage(im,0,0,W,H);
if($('eb').checked){const I=x.getImageData(0,0,W,H),o=bw(I.data,W,H);for(let i=0;i<W*H;i++)I.data[4*i]=I.data[4*i+1]=I.data[4*i+2]=o[i];x.putImageData(I,0,0)}
const raw=hx(v.raw),nm=hx(v.norm),[cx,R,D,y0,sl,bo]=v.g,q=R*Math.sqrt(D*D-1),use=v.k>=0&&R>0,sure=v.score>=.6;let miss=0;
const ex=i=>+v.want[i],bad=i=>(nm[i]>128)!=!!ex(i)&&ex(Math.max(0,i-2))==ex(i)&&ex(Math.min(254,i+2))==ex(i);
x.strokeStyle='#39f';x.lineWidth=1.5;x.setLineDash([10,8]);x.beginPath();x.moveTo(0,240);x.lineTo(W,240);x.stroke();x.setLineDash([]);
if(use)for(let i=0;i<255;i++){const a=(i-127)*360/1016*Math.PI/180,X=cx+q*Math.sin(a)/(D-Math.cos(a)),Y=y0+sl*(X-cx)+bo*Math.cos(a);
const b=sure&&bad(i);miss+=b;x.fillStyle=!sure?'#f90':b?'#e22':'#0a5';x.fillRect(X-1.5,Y-2,3,4)}
if(v.ok){x.strokeStyle='#06f';x.lineWidth=3;x.strokeRect(v.mark[0]-9,v.mark[1]-4,18,v.mark[2]-v.mark[1]+8)}
const l=$('el').getContext('2d'),c=640/255;l.clearRect(0,0,640,120);
if(use)for(let i=0;i<255;i++){const f=(y,s)=>{l.fillStyle=s;l.fillRect(i*c,y,c+1,36)};f(0,`rgb(${raw[i]},${raw[i]},${raw[i]})`);
f(41,sure&&bad(i)?'#e22':nm[i]>128?'#000':'#eee');if(sure)f(82,ex(i)?'#000':'#eee')}
$('es').textContent=B(v.stage)+(v.find_ms?(ja?'（$）':' ($)').replace('$',T('last search $ s',(v.find_ms/1000).toFixed(1))):'');$('es').style.color=v.ok?'#084':'#b40';
const V=[0,1,2].map(j=>{const m=[[0,0],[0,0]];for(let i=j*85;i<j*85+85;i++){m[ex(i)][0]+=raw[i];m[ex(i)][1]++}return m.map(q=>q[1]?Math.round(q[0]/q[1]):null)}),N=['left','center','right'].map(k=>T(k));
const C=V.map(t=>t[0]===null||t[1]===null?null:t[0]-t[1]),mx=Math.max(...C),tip=[];
if(use&&sure)C.forEach((k,j)=>{if(k!==null&&k<25)tip.push(T('$: low contrast (shadow, too dark, or glare)',N[j]));else if(k!==null&&k<mx*.35)tip.push(T('$: harder to see than the rest',N[j]));if(V[j][0]>250)tip.push(T('$: overexposed',N[j]))});
if(use&&sure&&Math.abs(y0+bo-240)>45)tip.push(y0+bo<240?T('raise the camera a little to level the stripes'):T('lower the camera a little to level the stripes'));
$('et').textContent=use&&sure?[T('match $ (0.80 to pass)',v.score.toFixed(2)),T('mismatch $%',Math.round(miss/2.55)),T('contrast: $',C.map((k,j)=>N[j]+' '+(k??'-')).join(' ')),...tip].join(' / '):T('Tape not found yet. Move the camera or the light until the stripes are clearly separated in the black-and-white image');
}catch(e){$('es').textContent=T('Could not get an image')}setTimeout(eye,500)}eye();
</script></html>)HTML";

static esp_err_t hIndex(httpd_req_t *r) {
  httpd_resp_set_type(r, "text/html; charset=utf-8");
  if (camErr != ESP_OK) {
    char m[80];
    snprintf(m, sizeof m, "Camera init failed: 0x%x (%s)", camErr, esp_err_to_name(camErr));
    return httpd_resp_sendstr(r, m);
  }
  return httpd_resp_send(r, PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t hPgm(httpd_req_t *r) {
  camera_fb_t *fb = grab();
  if (!fb) return fail(r, "no frame");
  char head[80];
  int n = snprintf(head, sizeof head, "P5\n# Casa grind sensor (AtomS3R-CAM)\n%u %u\n255\n", fb->width, fb->height);
  httpd_resp_set_type(r, "image/x-portable-graymap");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  esp_err_t e = httpd_resp_send_chunk(r, head, n);
  for (size_t o = 0; e == ESP_OK && o < fb->len; o += 8192)
    e = httpd_resp_send_chunk(r, (const char *)fb->buf + o, min((size_t)8192, fb->len - o));
  esp_camera_fb_return(fb);
  return e == ESP_OK ? httpd_resp_send_chunk(r, nullptr, 0) : e;
}

static bool grabJpeg(uint8_t **buf, size_t *len, int quality) {
  camera_fb_t *fb = grab();
  if (!fb) return false;
  bool ok = frame2jpg(fb, quality, buf, len);
  esp_camera_fb_return(fb);
  return ok;
}

static esp_err_t hJpg(httpd_req_t *r) {
  uint8_t *b = nullptr; size_t n = 0;
  if (!grabJpeg(&b, &n, 90)) return fail(r, "no frame");
  httpd_resp_set_type(r, "image/jpeg");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  esp_err_t e = httpd_resp_send(r, (const char *)b, n);
  free(b);
  return e;
}

static esp_err_t hStream(httpd_req_t *r) {
  httpd_resp_set_type(r, "multipart/x-mixed-replace;boundary=frame");
  esp_err_t e = ESP_OK;
  while (e == ESP_OK) {
    uint8_t *b = nullptr; size_t n = 0; char h[96];
    if (!grabJpeg(&b, &n, 70)) return ESP_FAIL;
    int k = snprintf(h, sizeof h, "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)n);
    e = httpd_resp_send_chunk(r, h, k);
    if (e == ESP_OK) e = httpd_resp_send_chunk(r, (const char *)b, n);
    if (e == ESP_OK) e = httpd_resp_send_chunk(r, "\r\n", 2);
    free(b);
    delay(10);
  }
  return e;
}

// ---- Sending to Decaid ----
// Sends only the grind setting with PUT /api/v1/workflow. Decaid keeps every other field as it is.
// The value at the end of the shot is stored in the shot history.
static char decaidHost[48] = "", decaidMsg[96] = "Not set";
static bool decaidChanged = false;

static void decaidSay(const char *fmt, ...) {
  char m[96]; va_list a; va_start(a, fmt); vsnprintf(m, sizeof m, fmt, a); va_end(a);
  portENTER_CRITICAL(&mux); strcpy(decaidMsg, m); portEXIT_CRITICAL(&mux);
}

static int decaidPut(const char *host, const char *val) {
  HTTPClient http;
  http.setConnectTimeout(3000); http.setTimeout(8000);
  if (!http.begin(String("http://") + host + ":8080/api/v1/workflow")) return -100;
  http.addHeader("Content-Type", "application/json");
  int code = http.PUT(String("{\"context\":{\"grinderSetting\":\"") + val + "\"}}");
  http.end();
  return code;
}

// Reads the value back from Decaid, to notice when switching recipes has overwritten it
static bool decaidGet(const char *host, String &val) {
  HTTPClient http;
  http.setConnectTimeout(3000); http.setTimeout(8000);
  if (!http.begin(String("http://") + host + ":8080/api/v1/workflow")) return false;
  bool ok = http.GET() == 200 && http.getSize() < 80000;
  if (ok) {
    String j = http.getString();
    ok = j.startsWith("{");
    const char *key = "\"grinderSetting\":\"";
    int i = j.indexOf(key);
    val = "";
    if (i >= 0) { i += strlen(key); int e = j.indexOf('"', i); if (e > i) val = j.substring(i, e); }
  }
  http.end();
  return ok;
}

static void decaidTask(void *) {
  char host[48], sent[12] = ""; float cand = -1; uint32_t since = 0, checked = 0, retryAt = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(500));
    portENTER_CRITICAL(&mux);
    Reading x = reading; strcpy(host, decaidHost); bool ch = decaidChanged; decaidChanged = false;
    portEXIT_CRITICAL(&mux);
    uint32_t now = millis();
    if (ch) { sent[0] = 0; retryAt = now; }
    if (!*host) { if (ch) decaidSay("Not set"); continue; }
    if (updating || WiFi.status() != WL_CONNECTED) continue;
    if (!x.ok || !calibrated || now - x.at > 5000) { cand = -1; continue; }   // send nothing while unreadable or not calibrated
    if (cand < 0 || fabsf(x.value - cand) > 0.003f * GRINDER_UNITS) { cand = x.value; since = now; continue; }
    if (now - since < 3000 || (int32_t)(now - retryAt) < 0) continue;  // settled once it has not moved for 3 s
    bool need = !*sent || fabsf(x.value - atof(sent)) >= 0.003f * GRINDER_UNITS;
    if (!need && now - checked > 60000) {
      String v; checked = now;
      if (decaidGet(host, v) && v != sent) need = true;
    }
    if (!need) continue;
    char val[12]; snprintf(val, sizeof val, "%.2f", x.value);
    int code = decaidPut(host, val);
    if (code == 200) {
      strcpy(sent, val); checked = millis();
      decaidSay("Sent %s", val);
    } else {
      sent[0] = 0; retryAt = millis() + 15000;
      if (code < 0) decaidSay("No connection (%s)", HTTPClient::errorToString(code).c_str());
      else decaidSay("Rejected (HTTP %d)", code);
    }
    Serial.printf("decaid PUT %s -> %d\n", val, code);
  }
}

static esp_err_t hStatus(httpd_req_t *r) {
  camera_fb_t *fb = grab();
  if (!fb) return fail(r, "no frame");
  uint32_t white = 0, black = 0, sum = 0, n = 0;
  for (size_t i = 0; i < fb->len; i += 7, n++) {
    uint8_t p = fb->buf[i];
    sum += p; white += p >= 250; black += p <= 5;
  }
  esp_camera_fb_return(fb);
  char j[500], dh[48], dm[96];
  portENTER_CRITICAL(&mux); strcpy(dh, decaidHost); strcpy(dm, decaidMsg); portEXIT_CRITICAL(&mux);
  snprintf(j, sizeof j, "{\"white\":%.1f,\"black\":%.1f,\"mean\":%u,\"target\":%d,\"locked\":%s,\"rssi\":%d,\"heap\":%u,\"decaid_host\":\"%s\",\"decaid\":\"%s\",\"dir\":\"%s\",\"version\":\"" FW_VERSION "\"}",
           100.0f * white / n, 100.0f * black / n, (unsigned)(sum / n), aeTarget, aeLocked ? "true" : "false",
           (int)WiFi.RSSI(), (unsigned)ESP.getFreeHeap(), dh, dm, dirSign > 0 ? "cw" : "ccw");
  httpd_resp_set_type(r, "application/json");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  return httpd_resp_sendstr(r, j);
}

static esp_err_t hReading(httpd_req_t *r) {
  portENTER_CRITICAL(&mux); Reading x = reading; portEXIT_CRITICAL(&mux);
  uint32_t age = millis() - x.at;
  if (x.ok && age > 10000) { x.ok = false; x.reason = "Readings have stopped"; }
  char j[480];
  snprintf(j, sizeof j, "{\"ok\":%s,\"setting\":%s%.2f%s,\"raw\":%.3f,\"spread\":%.3f,\"reason\":\"%s\",\"score\":%.3f,\"mark\":%.2f,\"edges\":%d,\"edge_rms\":%.2f,\"offset\":%.3f,\"calibrated\":%s,\"tape\":%d,\"gap\":%.2f,\"age_ms\":%u,\"read_ms\":%.0f}",
           x.ok ? "true" : "false", x.ok ? "" : "null,\"last\":", x.value, "", x.raw, x.spread, x.reason, x.score, x.mark, x.edges, x.rms, offsetCal, calibrated ? "true" : "false", reader.tapeKind, reader.gap, (unsigned)age, x.ms);
  httpd_resp_set_type(r, "application/json; charset=utf-8");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  return httpd_resp_sendstr(r, j);
}

static esp_err_t hView(httpd_req_t *r) {
  static View v; static char j[2000];       // one server handles one request at a time, so static is safe
  portENTER_CRITICAL(&mux); v = view; portEXIT_CRITICAL(&mux);
  int n = snprintf(j, sizeof j, "{\"g\":[%.2f,%.2f,%.3f,%.2f,%.4f,%.2f],\"k\":%d,\"ok\":%s,\"score\":%.3f,\"mark\":[%.1f,%.1f,%.1f],\"find_ms\":%d,\"stage\":\"%s\",\"raw\":\"",
                   v.g.cx, v.g.R, 1 + expf(v.g.lD), v.g.y0, v.g.slope, v.g.bow, v.k, v.ok ? "true" : "false", v.score, v.mx, v.my0, v.my1, v.findMs, v.stage);
  for (int i = 0; i < ringread::NS; i++) n += sprintf(j + n, "%02x", v.raw[i]);
  n += sprintf(j + n, "\",\"norm\":\"");
  for (int i = 0; i < ringread::NS; i++) n += sprintf(j + n, "%02x", v.norm[i]);
  n += sprintf(j + n, "\",\"want\":\"");
  for (int i = 0; i < ringread::NS; i++) j[n++] = '0' + v.want[i];
  strcpy(j + n, "\"}");
  httpd_resp_set_type(r, "application/json; charset=utf-8");
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  return httpd_resp_sendstr(r, j);
}

// Clears the calibration. Nothing is sent to Decaid until it is calibrated again
static void clearCal() {
  calibrated = false; offsetCal = 0; calAt = millis(); dropHist = true;
  prefs.remove("zero1"); prefs.remove("zero2"); prefs.remove("regv");
  decaidSay("Waiting for calibration");
  portENTER_CRITICAL(&mux); decaidChanged = true; portEXIT_CRITICAL(&mux);   // send again after calibration even if the value is the same
}

static float wrapHalf(float d) { return fmodf(d + 3.5f * GRINDER_UNITS, GRINDER_UNITS) - 0.5f * GRINDER_UNITS; }

static esp_err_t hSet(httpd_req_t *r) {
  char q[64], v[8];
  httpd_resp_set_type(r, "text/plain; charset=utf-8");
  if (httpd_req_get_url_query_str(r, q, sizeof q) == ESP_OK) {
    if (httpd_query_key_value(q, "target", v, sizeof v) == ESP_OK) aeTarget = constrain(atoi(v), 16, 144);
    if (httpd_query_key_value(q, "lock", v, sizeof v) == ESP_OK) aeLocked = atoi(v) != 0;
    if (httpd_query_key_value(q, "find", v, sizeof v) == ESP_OK) { resetRoll = true; manual = true; wantFind = true; }
    if (httpd_query_key_value(q, "reset", v, sizeof v) == ESP_OK) {
      clearCal(); resetRoll = true; manual = true; wantFind = true;
      return httpd_resp_sendstr(r, "Calibration cleared. Once it reads again, enter the current dial value");
    }
    if (httpd_query_key_value(q, "dir", v, sizeof v) == ESP_OK) {
      int d = !strcmp(v, "cw") ? 1 : !strcmp(v, "ccw") ? -1 : 0;
      if (!d) return httpd_resp_sendstr(r, "Use cw or ccw");
      if (d == dirSign) return httpd_resp_sendstr(r, "Already set to this direction");
      clearCal(); dirSign = d; prefs.putInt("dir", d);
      return httpd_resp_sendstr(r, "Direction changed. Enter the current dial value again");
    }
    char h[48];
    if (httpd_query_key_value(q, "decaid", h, sizeof h) == ESP_OK) {
      for (char *p = h; *p; p++) if (!isalnum((unsigned char)*p) && *p != '.' && *p != '-') return httpd_resp_sendstr(r, "Enter only an IP address or a .local name");
      prefs.putString("decaid", h);
      portENTER_CRITICAL(&mux); strcpy(decaidHost, h); decaidChanged = true; portEXIT_CRITICAL(&mux);
      return httpd_resp_sendstr(r, *h ? "Saved" : "Sending stopped");
    }
    if (httpd_query_key_value(q, "true", v, sizeof v) == ESP_OK) {
      char *end; float t = strtof(v, &end);
      portENTER_CRITICAL(&mux); Reading x = reading; portEXIT_CRITICAL(&mux);
      if (end == v || !(t >= 0 && t <= 2 * GRINDER_UNITS)) return httpd_resp_sendstr(r, "Enter the number on the dial");
      if (!x.ok || millis() - x.at > 5000) return httpd_resp_sendstr(r, "Not calibrated: nothing can be read right now");
      if (millis() - calAt < 2000) return httpd_resp_sendstr(r, "Wait 2 seconds and press again");   // do not use a reading from before the change
      float d = wrapHalf(t - x.value);
      bool first = !prefs.isKey(offKey());     // the first calibration accepts any tape start position
      if (!first && fabsf(d) > 0.05f * GRINDER_UNITS) {
        float v0 = prefs.getFloat("regv", -1);  // would it fit if the dial had moved the other way since the last calibration?
        if (v0 >= 0 && fabsf(wrapHalf(t - (2 * v0 - x.value))) < 0.05f * GRINDER_UNITS)
          return httpd_resp_sendstr(r, "The direction seems to be reversed. Change it under Camera position and direction, then calibrate again");
        return httpd_resp_sendstr(r, "Too far from the last calibration. Check the dial and the image. If you moved the camera or the mark, clear the calibration first");
      }
      offsetCal += d; prefs.putFloat(offKey(), offsetCal); prefs.putFloat("regv", t);
      calAt = millis(); dropHist = true; calibrated = true;
      return httpd_resp_sendstr(r, first ? "Calibrated. Turn the dial a little and check that the value moves the same way" : "Calibrated");
    }
    applyExposure();
    prefs.putInt("target", aeTarget); prefs.putBool("lock", aeLocked);
  }
  return httpd_resp_sendstr(r, "ok");
}

#ifdef OTA_PASS
// The password itself is never sent. A one-time nonce and the MD5 of the file are signed with HMAC, keyed by the password
static char nonce[33] = "";
static uint32_t nonceAt = 0;

static void toHex(const uint8_t *b, int n, char *out) { for (int i = 0; i < n; i++) sprintf(out + 2 * i, "%02x", b[i]); }

static esp_err_t hNonce(httpd_req_t *r) {
  uint8_t b[16]; esp_fill_random(b, sizeof b);
  toHex(b, 16, nonce); nonceAt = millis();
  httpd_resp_set_hdr(r, "Cache-Control", "no-store");
  return httpd_resp_sendstr(r, nonce);
}

static bool authOk(const char *auth, const char *md5) {
  bool fresh = strlen(nonce) == 32 && millis() - nonceAt < 60000;
  char msg[80], want[65]; uint8_t mac[32];
  snprintf(msg, sizeof msg, "%s:%s", nonce, md5);
  nonce[0] = 0;                           // never reuse
  if (!fresh || strlen(OTA_PASS) < 8 || strlen(auth) != 64) return false;
  if (mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), (const uint8_t *)OTA_PASS, strlen(OTA_PASS),
                      (const uint8_t *)msg, strlen(msg), mac)) return false;
  toHex(mac, 32, want);
  uint8_t diff = 0; for (int i = 0; i < 64; i++) diff |= want[i] ^ auth[i];
  return diff == 0;
}

// The computer pushes the file. The board never connects back, so the computer's firewall is not involved
static esp_err_t hUpdate(httpd_req_t *r) {
  char auth[65] = "", md5[33] = "";
  httpd_req_get_hdr_value_str(r, "X-OTA-Auth", auth, sizeof auth);
  esp_err_t gotMd5 = httpd_req_get_hdr_value_str(r, "X-MD5", md5, sizeof md5);
  if (!authOk(auth, md5)) {
    delay(1000);
    httpd_resp_set_status(r, "403 Forbidden");
    httpd_resp_sendstr(r, "authentication failed\n");
    return ESP_FAIL;                      // close without receiving the rest
  }
  if (gotMd5 != ESP_OK || strlen(md5) != 32 || r->content_len < 100000) {
    httpd_resp_set_status(r, "400 Bad Request");
    httpd_resp_sendstr(r, "bad request\n");
    return ESP_FAIL;
  }
  if (updating) return fail(r, "busy\n");
  stopCamera();
  bool ok = Update.begin(r->content_len) && Update.setMD5(md5);
  static uint8_t buf[4096];
  int left = r->content_len, stall = 0;
  while (ok && left > 0) {
    int n = httpd_req_recv(r, (char *)buf, min(left, (int)sizeof buf));
    if (n == HTTPD_SOCK_ERR_TIMEOUT && ++stall < 4) continue;
    if (n <= 0) { ok = false; break; }
    stall = 0; left -= n;
    ok = Update.write(buf, n) == (size_t)n;
  }
  ok = ok && Update.end();
  if (!ok) { Update.abort(); httpd_resp_set_status(r, "500 Internal Server Error"); }
  httpd_resp_sendstr(r, ok ? "updated, restarting\n" : "failed, restarting the current version\n");
  delay(500);
  ESP.restart();
  return ESP_OK;
}
#endif

static void route(httpd_handle_t s, const char *uri, esp_err_t (*fn)(httpd_req_t *), httpd_method_t m = HTTP_GET) {
  httpd_uri_t u = {};
  u.uri = uri; u.method = m; u.handler = fn;
  httpd_register_uri_handler(s, &u);
}

static void serverBegin() {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG();
  c.max_uri_handlers = 12;
  c.lru_purge_enable = true;
  c.stack_size = 8192;
  httpd_handle_t web = nullptr, stream = nullptr;
  if (httpd_start(&web, &c) == ESP_OK) {
    route(web, "/", hIndex);
    route(web, "/capture.pgm", hPgm);
    route(web, "/capture.jpg", hJpg);
    route(web, "/status", hStatus);
    route(web, "/set", hSet);
    route(web, "/reading", hReading);
    route(web, "/view", hView);
#ifdef OTA_PASS
    route(web, "/nonce", hNonce);
    route(web, "/update", hUpdate, HTTP_POST);
#endif
  }
  c.server_port = 81;     // the video never ends, so it gets its own server
  c.ctrl_port += 1;
  if (httpd_start(&stream, &c) == ESP_OK) route(stream, "/stream", hStream);
}

static void loadOffset() { calibrated = prefs.isKey(offKey()); offsetCal = calibrated ? prefs.getFloat(offKey(), 0) : 0; }

static void setStage(const char *stage) { portENTER_CRITICAL(&mux); view.stage = stage; portEXIT_CRITICAL(&mux); }

// Update the waveforms shown on the page
static void publishView(const ringread::Image &im, const ringread::Geom &g, const ringread::Result &r, int findMs) {
  static View v;
  v.g = g; v.k = reader.view(im, g, v.raw, v.norm, v.want);
  v.ok = r.ok; v.score = r.score; v.mx = r.mx; v.my0 = r.my0; v.my1 = r.my1; v.findMs = findMs;
  portENTER_CRITICAL(&mux); v.stage = view.stage; view = v; portEXIT_CRITICAL(&mux);
}

// Reading loop. The value is the median of the last 5 readings.
// When the tape is lost, search near the last good position first, then the whole image
static void readTask(void *) {
  float hist[5]; int n = 0, bad = 0, findMs = 0, okCount = 0; float usual = 0, savedGap = reader.gap; uint32_t gapAt = 0; ringread::Geom good = geom;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(bad > 2 ? 30 : 150));
    Reading x = {}; x.reason = "";
    camera_fb_t *fb = work ? grab() : nullptr;
    if (!fb || fb->width != 640 || fb->height != 480) {
      if (fb) esp_camera_fb_return(fb);
      x.reason = "No image from the camera"; x.at = millis(); n = 0;
      portENTER_CRITICAL(&mux); reading = x; portEXIT_CRITICAL(&mux);
      vTaskDelay(pdMS_TO_TICKS(300));
      continue;
    }
    memcpy(work, fb->buf, 640 * 480);
    esp_camera_fb_return(fb);
    ringread::Image im = {work, 640, 480};
    uint32_t t = micros();
    ringread::Geom g = good; ringread::Result r;
    if (good.R > 0 && !wantFind) {
      r = reader.read(im, g);               // re-aligning the height is slow: only when needed, and once every 10 frames
      if (!r.ok || r.score < usual - 0.02f || ++okCount % 10 == 0) { g = good; reader.track(im, g); r = reader.read(im, g); usual = r.score; }
    }
    x.ms = (micros() - t) / 1000.0f;
    bool searched = false;
    if (!r.ok && (wantFind || bad >= 2)) {   // three misses in a row: start searching right away
      bool wide = wantFind || good.R <= 0 || bad > 2;   // search nearby only once
      wantFind = false; searched = true;
      setStage(wide ? "Searching the whole image" : "Searching nearby");
      uint32_t f = millis(); ringread::Geom c = good; bool asked = manual; manual = false;
      bool hit = wide ? reader.locate(im, c) : reader.locateNear(im, c);
      if (!hit && asked) {                  // when the user asked for the search, also try the other kind of tape
        int kind = reader.tapeKind; reader.begin(3 - kind); ringread::Geom o = good;
        if (reader.locate(im, o)) { c = o; hit = true; prefs.putInt("tape", 3 - kind); prefs.putFloat("gap", 0); savedGap = 0; loadOffset(); }
        else { reader.begin(kind); reader.gap = savedGap; }
      }
      findMs = millis() - f;
      Serial.printf("%s search %s in %d ms\n", wide ? "wide" : "near", hit ? "OK" : "failed", findMs);
      if (c.R > 0) {
        float old = reader.roll;
        // Take a new roll reference only when the camera has moved (to keep it apart from a tape wrapped at a slant)
        bool moved = !rollSet || resetRoll || fabsf(c.cx - rollCx) > 12 || fabsf(c.R - rollR) > 10;
        if (moved) reader.roll = c.slope;
        ringread::Result q = reader.read(im, c);
        if (hit && q.ok) {
          g = c; r = q; prefs.putBytes("geom", &g, sizeof g);
          if (moved) {
            rollCx = c.cx; rollR = c.R; rollSet = true; resetRoll = false;
            float v[3] = {c.slope, c.cx, c.R}; prefs.putBytes("roll", v, sizeof v);
          }
        } else { reader.roll = old; if (!r.score || q.score > r.score) { g = c; r = q; } }
      }
    }
    x.ok = r.ok; x.reason = g.R > 0 ? r.reason : "Tape not found";
    x.score = r.score; x.mark = r.markScore; x.rms = r.edgeRms; x.edges = r.edgesGood;
    if (r.ok) {
      bad = 0; good = g; setStage("Reading");
      if (r.gapSeen && r.edgeRms < 0.2f && fabsf(r.gap) < 4) {   // when the seam is visible, slowly learn its gap
        reader.gap += 0.05f * (r.gap - reader.gap);
        if (fabsf(reader.gap - savedGap) > 0.1f && millis() - gapAt > 60000) { prefs.putFloat("gap", savedGap = reader.gap); gapAt = millis(); }
      }
      x.raw = ringread::setting(r, offsetCal, dirSign);
      if (dropHist) { dropHist = false; n = 0; }
      if (n && fabsf(x.raw - hist[n - 1]) > 0.015f * GRINDER_UNITS) n = 0;      // drop old values while the dial is turning
      if (n == 5) { memmove(hist, hist + 1, 4 * sizeof(float)); n = 4; }
      hist[n++] = x.raw;
      float s[5]; memcpy(s, hist, sizeof s); std::sort(s, s + n);
      x.value = s[n / 2]; x.spread = s[n - 1] - s[0];
    } else {
      n = 0; bad = bad < 9000 ? bad + 1 : 9;
      if (!searched) setStage("Checking");
    }
    x.at = millis();
    portENTER_CRITICAL(&mux); reading = x; portEXIT_CRITICAL(&mux);
    if (g.R > 0) publishView(im, g, r, findMs);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.printf("\nCasa camera viewer / PSRAM %u bytes\n", (unsigned)ESP.getPsramSize());
  prefs.begin("casagrind");
  aeTarget = prefs.getInt("target", 32);
  bool lock = prefs.getBool("lock", false);
  if (prefs.getBytes("geom", &geom, sizeof geom) == sizeof geom) wantFind = false;
  strlcpy(decaidHost, prefs.getString("decaid", DECAID_HOST).c_str(), sizeof decaidHost);
  if (*decaidHost) strcpy(decaidMsg, "Waiting for a stable setting");
  float v[3];
  if (prefs.getBytes("roll", v, sizeof v) == sizeof v) { reader.roll = v[0]; rollCx = v[1]; rollR = v[2]; rollSet = true; }
  else wantFind = true;
  work = (uint8_t *)ps_malloc(640 * 480);
  reader.begin(prefs.getInt("tape", 1));
  reader.gap = prefs.getFloat("gap", 0);
  dirSign = prefs.getInt("dir", GRINDER_SIGN) < 0 ? -1 : 1;
  loadOffset();
  camErr = cameraBegin();
  if (camErr == ESP_OK) {
    sensor_t *s = esp_camera_sensor_get();
    Serial.printf("camera OK, PID 0x%x\n", s ? s->id.PID : 0);
    applyExposure();              // let auto exposure settle before locking it
    if (lock) { delay(3000); aeLocked = true; applyExposure(); }
  } else {
    Serial.printf("camera FAILED: 0x%x (%s)\n", camErr, esp_err_to_name(camErr));
  }
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOST);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  serverBegin();
  xTaskCreatePinnedToCore(decaidTask, "decaid", 8192, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(readTask, "read", 20480, nullptr, 1, nullptr, 1);
}

void loop() {
  static bool mdns = false;
  static uint32_t last = 0;
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !mdns) {
    mdns = MDNS.begin(HOST);
    if (mdns) MDNS.addService("http", "tcp", 80);
  }
  if (millis() - last > 5000) {
    last = millis();
    portENTER_CRITICAL(&mux); Reading x = reading; portEXIT_CRITICAL(&mux);
    if (x.ok) Serial.printf("setting %.2f (spread %.3f, %.0f ms)\n", x.value, x.spread, x.ms);
    else Serial.printf("no reading: %s\n", x.reason);
    if (up) Serial.printf("open http://%s.local/  or  http://%s/\n", HOST, WiFi.localIP().toString().c_str());
    else Serial.printf("Wi-Fi waiting (status %d). Check SSID / password / 2.4GHz\n", WiFi.status());
  }
  delay(100);
}
