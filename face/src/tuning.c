/* SPDX-License-Identifier: MIT */
/* Live Eye + Mouth Tuning Config & Lightweight Embedded HTTP Settings Panel (:8180) */
#define _GNU_SOURCE
#include "tuning.h"

#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

static inline float clampf_t(float v, float lo, float hi)
{
    if (!isfinite(v)) return lo;
    return v < lo ? lo : (v > hi ? hi : v);
}

void pico4e_tuning_defaults(pico4e_tuning_t *t)
{
    memset(t, 0, sizeof(*t));
    t->jaw_open_gain      = 1.25f;
    t->mouth_expr_gain    = 1.30f;
    t->mouth_close_gain   = 0.65f;
    t->funnel_pucker_gain = 1.35f;
    t->tongue_threshold   = 0.18f;
    t->tongue_gain        = 2.00f;
    t->mouth_deadzone     = 0.02f;
    t->mouth_smoothing    = 0.08f;
    t->pico_refinements   = true;

    t->gaze_scale_x       = 1.00f;
    t->gaze_scale_y       = 1.00f;
    t->invert_gaze_x      = false;
    t->invert_gaze_y      = false;
    t->eye_open_gain      = 1.00f;
    t->eye_wide_gain      = 0.35f;
    t->brow_gain          = 1.20f;
    t->eye_smoothing      = 0.12f;

    t->send_eyes          = true;
    t->send_face          = true;
    t->send_vrc_native    = true;
    t->send_vrcft_float   = true;
    t->send_vrcft_binary  = true;

    t->has_neutral_cal    = false;
}

void pico4e_tuning_clamp(pico4e_tuning_t *t)
{
    t->jaw_open_gain      = clampf_t(t->jaw_open_gain,      0.2f, 3.0f);
    t->mouth_expr_gain    = clampf_t(t->mouth_expr_gain,    0.2f, 3.0f);
    t->mouth_close_gain   = clampf_t(t->mouth_close_gain,   0.0f, 2.0f);
    t->funnel_pucker_gain = clampf_t(t->funnel_pucker_gain, 0.2f, 3.0f);
    t->tongue_threshold   = clampf_t(t->tongue_threshold,   0.02f, 0.60f);
    t->tongue_gain        = clampf_t(t->tongue_gain,        0.2f, 5.0f);
    t->mouth_deadzone     = clampf_t(t->mouth_deadzone,     0.0f, 0.25f);
    t->mouth_smoothing    = clampf_t(t->mouth_smoothing,    0.0f, 0.85f);

    t->gaze_scale_x       = clampf_t(t->gaze_scale_x,       0.4f, 2.0f);
    t->gaze_scale_y       = clampf_t(t->gaze_scale_y,       0.4f, 2.0f);
    t->eye_open_gain      = clampf_t(t->eye_open_gain,      0.5f, 1.5f);
    t->eye_wide_gain      = clampf_t(t->eye_wide_gain,      0.0f, 1.5f);
    t->brow_gain          = clampf_t(t->brow_gain,          0.2f, 2.5f);
    t->eye_smoothing      = clampf_t(t->eye_smoothing,      0.0f, 0.85f);

    for (int i = 0; i < PICO_BS_COUNT; i++)
        t->neutral_offset[i] = clampf_t(t->neutral_offset[i], 0.0f, 0.65f);
}

/* Indices that should NOT have neutral calibration subtracted (eye gaze/blinks, tongue) */
static bool is_calibratable_bs(int i)
{
    switch (i) {
    case PICO_BS_EYE_LOOK_DOWN_L:
    case PICO_BS_EYE_LOOK_IN_L:
    case PICO_BS_EYE_LOOK_UP_L:
    case PICO_BS_EYE_LOOK_OUT_L:
    case PICO_BS_EYE_LOOK_DOWN_R:
    case PICO_BS_EYE_LOOK_IN_R:
    case PICO_BS_EYE_LOOK_UP_R:
    case PICO_BS_EYE_LOOK_OUT_R:
    case PICO_BS_EYE_BLINK_L:
    case PICO_BS_EYE_BLINK_R:
    case PICO_BS_TONGUE_OUT:
        return false;
    default:
        return i >= 0 && i < 52;
    }
}

void pico4e_tuning_calibrate_neutral(pico4e_tuning_t *t, const float raw_bs[PICO_BS_COUNT])
{
    memset(t->neutral_offset, 0, sizeof(t->neutral_offset));
    for (int i = 0; i < 52; i++) {
        if (!is_calibratable_bs(i)) continue;
        float v = clampf_t(raw_bs[i], 0.0f, 1.0f);
        /* Cap neutral offset at 0.60 so expressions still have plenty of dynamic range */
        if (v > 0.02f)
            t->neutral_offset[i] = (v > 0.60f) ? 0.60f : v;
    }
    t->has_neutral_cal = true;
}

void pico4e_tuning_clear_neutral(pico4e_tuning_t *t)
{
    memset(t->neutral_offset, 0, sizeof(t->neutral_offset));
    t->has_neutral_cal = false;
}

/* ---- Minimal flat-JSON parser/serializer ---- */
static bool json_get_float(const char *js, const char *key, float *out)
{
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(js, pat);
    if (!p) return false;
    p += strlen(pat);
    while (*p && (*p == ' ' || *p == '\t' || *p == ':' || *p == '\n' || *p == '\r')) p++;
    char *end = NULL;
    double v = strtod(p, &end);
    if (end == p) return false;
    *out = (float)v;
    return true;
}

static bool json_get_bool(const char *js, const char *key, bool *out)
{
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(js, pat);
    if (!p) return false;
    p += strlen(pat);
    while (*p && (*p == ' ' || *p == '\t' || *p == ':' || *p == '\n' || *p == '\r')) p++;
    if (strncmp(p, "true", 4) == 0 || *p == '1') { *out = true; return true; }
    if (strncmp(p, "false", 5) == 0 || *p == '0') { *out = false; return true; }
    return false;
}

static void json_parse_tuning(const char *js, pico4e_tuning_t *t)
{
    json_get_float(js, "jaw_open_gain",      &t->jaw_open_gain);
    json_get_float(js, "mouth_expr_gain",    &t->mouth_expr_gain);
    json_get_float(js, "mouth_close_gain",   &t->mouth_close_gain);
    json_get_float(js, "funnel_pucker_gain", &t->funnel_pucker_gain);
    json_get_float(js, "tongue_threshold",   &t->tongue_threshold);
    json_get_float(js, "tongue_gain",        &t->tongue_gain);
    json_get_float(js, "mouth_deadzone",     &t->mouth_deadzone);
    json_get_float(js, "mouth_smoothing",    &t->mouth_smoothing);
    json_get_bool (js, "pico_refinements",   &t->pico_refinements);

    json_get_float(js, "gaze_scale_x",       &t->gaze_scale_x);
    json_get_float(js, "gaze_scale_y",       &t->gaze_scale_y);
    json_get_bool (js, "invert_gaze_x",      &t->invert_gaze_x);
    json_get_bool (js, "invert_gaze_y",      &t->invert_gaze_y);
    json_get_float(js, "eye_open_gain",      &t->eye_open_gain);
    json_get_float(js, "eye_wide_gain",      &t->eye_wide_gain);
    json_get_float(js, "brow_gain",          &t->brow_gain);
    json_get_float(js, "eye_smoothing",      &t->eye_smoothing);

    json_get_bool (js, "send_eyes",          &t->send_eyes);
    json_get_bool (js, "send_face",          &t->send_face);
    json_get_bool (js, "send_vrc_native",    &t->send_vrc_native);
    json_get_bool (js, "send_vrcft_float",   &t->send_vrcft_float);
    json_get_bool (js, "send_vrcft_binary",  &t->send_vrcft_binary);
    json_get_bool (js, "has_neutral_cal",    &t->has_neutral_cal);

    const char *np = strstr(js, "\"neutral_offset\"");
    if (np) {
        const char *lb = strchr(np, '[');
        if (lb) {
            const char *p = lb + 1;
            for (int i = 0; i < 52 && *p; i++) {
                while (*p && (*p == ' ' || *p == ',' || *p == '\n' || *p == '\r' || *p == '\t')) p++;
                if (*p == ']') break;
                char *end = NULL;
                double v = strtod(p, &end);
                if (end == p) break;
                t->neutral_offset[i] = (float)v;
                p = end;
            }
        }
    }
    pico4e_tuning_clamp(t);
}

static size_t format_tuning_json(const pico4e_tuning_t *t, char *buf, size_t sz)
{
    size_t n = (size_t)snprintf(buf, sz,
        "{"
        "\"jaw_open_gain\":%.3f,"
        "\"mouth_expr_gain\":%.3f,"
        "\"mouth_close_gain\":%.3f,"
        "\"funnel_pucker_gain\":%.3f,"
        "\"tongue_threshold\":%.3f,"
        "\"tongue_gain\":%.3f,"
        "\"mouth_deadzone\":%.3f,"
        "\"mouth_smoothing\":%.3f,"
        "\"pico_refinements\":%s,"
        "\"gaze_scale_x\":%.3f,"
        "\"gaze_scale_y\":%.3f,"
        "\"invert_gaze_x\":%s,"
        "\"invert_gaze_y\":%s,"
        "\"eye_open_gain\":%.3f,"
        "\"eye_wide_gain\":%.3f,"
        "\"brow_gain\":%.3f,"
        "\"eye_smoothing\":%.3f,"
        "\"send_eyes\":%s,"
        "\"send_face\":%s,"
        "\"send_vrc_native\":%s,"
        "\"send_vrcft_float\":%s,"
        "\"send_vrcft_binary\":%s,"
        "\"has_neutral_cal\":%s,"
        "\"neutral_offset\":[",
        t->jaw_open_gain, t->mouth_expr_gain, t->mouth_close_gain,
        t->funnel_pucker_gain, t->tongue_threshold, t->tongue_gain, t->mouth_deadzone,
        t->mouth_smoothing, t->pico_refinements ? "true" : "false",
        t->gaze_scale_x, t->gaze_scale_y,
        t->invert_gaze_x ? "true" : "false",
        t->invert_gaze_y ? "true" : "false",
        t->eye_open_gain, t->eye_wide_gain, t->brow_gain, t->eye_smoothing,
        t->send_eyes ? "true" : "false",
        t->send_face ? "true" : "false",
        t->send_vrc_native ? "true" : "false",
        t->send_vrcft_float ? "true" : "false",
        t->send_vrcft_binary ? "true" : "false",
        t->has_neutral_cal ? "true" : "false");
    for (int i = 0; i < 52 && n + 16 < sz; i++)
        n += (size_t)snprintf(buf + n, sz - n, "%s%.3f", i ? "," : "", t->neutral_offset[i]);
    if (n + 4 < sz)
        n += (size_t)snprintf(buf + n, sz - n, "]}");
    return n;
}

bool pico4e_tuning_load(pico4e_tuning_t *t, const char *path)
{
    pico4e_tuning_defaults(t);
    if (!path || !path[0]) return false;
    FILE *f = fopen(path, "r");
    if (!f) return false;
    char buf[4096];
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[n] = '\0';
    json_parse_tuning(buf, t);
    return true;
}

bool pico4e_tuning_save(const pico4e_tuning_t *t, const char *path)
{
    if (!path || !path[0]) return false;
    char tmp[300];
    snprintf(tmp, sizeof(tmp), "%.250s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return false;
    char buf[4096];
    size_t n = format_tuning_json(t, buf, sizeof(buf));
    size_t w = fwrite(buf, 1, n, f);
    fputc('\n', f);
    /* On disk before it replaces the old file, so a full disk or a power cut cannot leave it empty. */
    bool ok = w == n && fflush(f) == 0 && fsync(fileno(f)) == 0;
    if (fclose(f) != 0) ok = false;
    if (!ok) { unlink(tmp); return false; }
    return rename(tmp, path) == 0;
}

/* ---- Embedded Dark-Mode Live Control Panel HTML ---- */
static const char PANEL_HTML[] =
"<!doctype html><html lang=en><head><meta charset=utf-8>"
"<meta name=viewport content='width=device-width,initial-scale=1'>"
"<title>PICO 4E Eye &amp; Face Panel</title>"
"<style>"
":root{--bg:#0d1117;--card:#161b22;--bd:#30363d;--fg:#e6edf3;--mut:#8b949e;--acc:#58a6ff;--ok:#3fb950;--warn:#d29922;--err:#f85149}"
"*{box-sizing:border-box}body{margin:0;padding:14px;background:var(--bg);color:var(--fg);font:14px/1.45 system-ui,-apple-system,sans-serif;max-width:960px;margin:0 auto}"
"h1{font-size:18px;margin:0 0 10px;display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:8px}"
".pills{display:flex;flex-wrap:wrap;gap:6px;margin-bottom:12px}"
".pill{background:var(--card);border:1px solid var(--bd);border-radius:999px;padding:3px 10px;font-size:12px;color:var(--mut)}"
".pill b{color:var(--fg)}.pill.ok{border-color:#238636;color:#7ee787}.pill.warn{border-color:#9e6a03;color:#e3b341}"
".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:12px}"
".card{background:var(--card);border:1px solid var(--bd);border-radius:10px;padding:12px}"
".card h2{font-size:14px;margin:0 0 10px;color:var(--acc);text-transform:uppercase;letter-spacing:.04em}"
".row{display:flex;align-items:center;justify-content:space-between;gap:8px;margin:7px 0;user-select:none}"
".row label{font-size:13px;flex:1;color:var(--fg);cursor:pointer}.val{width:46px;text-align:right;font-variant-numeric:tabular-nums;color:var(--mut);font-size:12px}"
"input[type=range]{width:165px;height:20px;accent-color:var(--acc);cursor:pointer;touch-action:none}"
".meter{display:flex;align-items:center;gap:8px;margin:5px 0;font-size:12px;user-select:none}"
".meter span:first-child{width:108px;color:var(--mut)}"
".bar{flex:1;height:8px;background:#090c10;border-radius:4px;overflow:hidden;border:1px solid var(--bd)}"
".bar>i{display:block;height:100%;background:linear-gradient(90deg,#1f6feb,#58a6ff);width:0%;transition:width 60ms linear}"
".bar.m>i{background:linear-gradient(90deg,#238636,#3fb950)}"
".bar.t>i{background:linear-gradient(90deg,#a371f7,#d2a8ff)}"
".btns{display:flex;flex-wrap:wrap;gap:8px;margin-top:10px}"
"button{background:#21262d;color:var(--fg);border:1px solid var(--bd);border-radius:6px;padding:7px 12px;cursor:pointer;font-size:13px;user-select:none}"
"button:hover{border-color:var(--acc)}button.pri{background:#1f6feb;border-color:#388bfd}"
".chk{display:flex;align-items:center;gap:8px;margin:6px 0;font-size:13px;cursor:pointer;user-select:none}"
".note{font-size:12px;color:var(--mut);margin-top:8px}"
"</style></head><body>"
"<h1><span>PICO 4 Enterprise &mdash; Native Eye &amp; Face Panel</span>"
"<span id=saveState style='font-size:12px;color:var(--mut)'>connecting...</span></h1>"
"<div class=pills id=pills></div>"
"<div class=grid>"
"<div class=card><h2>Live Tracking Meters</h2><div id=meters></div>"
"<div class=btns>"
"<button class=pri onclick='post(\"/api/calibrate-neutral\")'>Calibrate Neutral Face</button>"
"<button onclick='post(\"/api/clear-neutral\")'>Clear Neutral</button>"
"<button onclick='post(\"/api/reset\")'>Reset Defaults</button>"
"</div>"
"<div class=note id=calNote>Relax your face and press <b>Calibrate Neutral Face</b> if resting smile/sneer sits too high.</div></div>"
"<div class=card><h2>Mouth &amp; Face Tuning</h2><div id=mouthSliders></div>"
"<label class=chk><input type=checkbox id=pico_refinements> PICO 4E Mouth Refinements (VRCFTPicoModule rules)</label>"
"<div class=note>Lower <b>Tongue Threshold</b> just above your resting <b>Tongue (raw)</b> meter for snappy bleps.</div></div>"
"<div class=card><h2>Eye &amp; Brow Tuning</h2><div id=eyeSliders></div>"
"<label class=chk><input type=checkbox id=invert_gaze_x> Invert Gaze X</label>"
"<label class=chk><input type=checkbox id=invert_gaze_y> Invert Gaze Y</label></div>"
"<div class=card><h2>OSC Outputs</h2>"
"<label class=chk><input type=checkbox id=send_eyes> Send Eye OSC (auto-yields if frameeyeosc runs)</label>"
"<label class=chk><input type=checkbox id=send_face> Send Mouth / Face OSC</label>"
"<label class=chk><input type=checkbox id=send_vrc_native> VRChat Native (/tracking/eye + /tracking/face/v1)</label>"
"<label class=chk><input type=checkbox id=send_vrcft_float> VRCFT v2 Floats (/avatar/parameters/FT/v2/*)</label>"
"<label class=chk><input type=checkbox id=send_vrcft_binary> VRCFT v2 Binary (/avatar/parameters/v2/*)</label>"
"<div class=note>Steam Frame <b>frameeyeosc panel</b> works side-by-side in SteamVR dashboard (+ &rarr; frameeyeosc panel).</div></div>"
"</div><script>"
"const M_SL=["
"['jaw_open_gain','Jaw Open Gain',0.2,2.5,0.05],"
"['mouth_expr_gain','Mouth Expressiveness',0.2,2.5,0.05],"
"['mouth_close_gain','MouthClosed Strength',0.0,1.5,0.05],"
"['funnel_pucker_gain','Funnel / Pucker Gain',0.2,2.5,0.05],"
"['tongue_threshold','Tongue Threshold',0.02,0.55,0.01],"
"['tongue_gain','Tongue Out Gain',0.2,5.0,0.05],"
"['mouth_deadzone','Mouth Deadzone',0.0,0.15,0.005],"
"['mouth_smoothing','Mouth Smoothing',0.0,0.85,0.02]];"
"const E_SL=["
"['gaze_scale_x','Gaze X Scale',0.5,1.8,0.05],"
"['gaze_scale_y','Gaze Y Scale',0.5,1.8,0.05],"
"['eye_open_gain','Eyelid Open Gain',0.5,1.5,0.05],"
"['eye_wide_gain','Eye Wide Gain',0.0,1.2,0.05],"
"['brow_gain','Brow Gain',0.2,2.2,0.05],"
"['eye_smoothing','Eye Smoothing',0.0,0.85,0.02]];"
"const CHKS=['pico_refinements','invert_gaze_x','invert_gaze_y','send_eyes','send_face','send_vrc_native','send_vrcft_float','send_vrcft_binary'];"
"const METER_DEF=["
"['Eye Open L/R',''],['Gaze X',''],['Gaze Y',''],"
"['Jaw Open','m'],['Mouth Closed','m'],['Smile L/R','m'],"
"['Frown L/R','m'],['Funnel','m'],['Pucker','m'],"
"['Cheek Puff','m'],['Tongue (raw)','t'],['Tongue Out','m'],['Brows','']];"
"let cfg=null,cfgLoaded=false,tmr=null,saving=false,polling=false;"
"const meterRefs=[];"
"(function initMeters(){const box=document.getElementById('meters');box.innerHTML='';for(const[lbl,cls]of METER_DEF){"
"const d=document.createElement('div');d.className='meter';"
"const s=document.createElement('span');s.textContent=lbl;"
"const b=document.createElement('div');b.className='bar'+(cls?' '+cls:'');"
"const i=document.createElement('i');b.appendChild(i);"
"const v=document.createElement('span');v.className='val';v.textContent='0.00';"
"d.append(s,b,v);box.appendChild(d);meterRefs.push([i,v]);}})();"
"const pillRefs={};"
"(function initPills(){const box=document.getElementById('pills');box.innerHTML='';"
"for(const id of['act','ir','et','ft','osc','ipd','cam','feo']){"
"const s=document.createElement('span');s.className='pill';if(id==='feo')s.style.display='none';box.appendChild(s);pillRefs[id]=s;}})();"
"function setPill(id,cls,html,show){const el=pillRefs[id];if(!el)return;el.className='pill'+(cls?' '+cls:'');if(el._h!==html){el.innerHTML=html;el._h=html;}if(show!==undefined)el.style.display=show?'':'none';}"
"function mkSliders(id,list){const el=document.getElementById(id);el.innerHTML='';for(const[k,lbl,mn,mx,st]of list){"
"const d=document.createElement('div');d.className='row';"
"const lb=document.createElement('label');lb.htmlFor=k;lb.textContent=lbl;"
"const inp=document.createElement('input');inp.type='range';inp.id=k;inp.min=mn;inp.max=mx;inp.step=st;"
"const val=document.createElement('span');val.className='val';val.id='v_'+k;val.textContent='-';"
"d.append(lb,inp,val);el.appendChild(d);"
"const upd=()=>{const v=Number(inp.value);val.textContent=v.toFixed(2);if(cfg){cfg[k]=v;scheduleSave();}};"
"inp.addEventListener('input',upd);inp.addEventListener('change',upd);}}"
"mkSliders('mouthSliders',M_SL);mkSliders('eyeSliders',E_SL);"
"for(const k of CHKS){document.getElementById(k).addEventListener('change',e=>{if(cfg){cfg[k]=e.target.checked;scheduleSave();}});}"
"function updateCalNote(hasCal){document.getElementById('calNote').innerHTML=hasCal?'<b style=color:var(--ok)>Neutral calibration active.</b> Press Clear Neutral to disable.':'Relax your face and press <b>Calibrate Neutral Face</b> if resting smile/sneer sits too high.';}"
"function applyCfg(t){cfg=Object.assign({},t);for(const[k]of[...M_SL,...E_SL]){const i=document.getElementById(k);if(i&&t[k]!==undefined){i.value=t[k];document.getElementById('v_'+k).textContent=Number(t[k]).toFixed(2);}}"
"for(const k of CHKS){const c=document.getElementById(k);if(c&&t[k]!==undefined)c.checked=!!t[k];}"
"updateCalNote(t.has_neutral_cal);}"
"function scheduleSave(){saving=true;document.getElementById('saveState').textContent='saving...';clearTimeout(tmr);tmr=setTimeout(async()=>{"
"try{const r=await fetch('/api/tuning',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cfg)});"
"if(r.ok){const j=await r.json();updateCalNote(j.has_neutral_cal);document.getElementById('saveState').textContent='saved';}"
"else{document.getElementById('saveState').textContent='save error';}}catch{document.getElementById('saveState').textContent='save failed';}saving=false;},120);}"
"async function post(url){saving=true;document.getElementById('saveState').textContent='updating...';"
"try{const r=await fetch(url,{method:'POST'});if(r.ok){const j=await r.json();applyCfg(j);document.getElementById('saveState').textContent='saved';}}"
"catch{document.getElementById('saveState').textContent='error';}saving=false;}"
"function pct(v){return Math.max(0,Math.min(100,Math.round(v*100)));}"
"async function poll(){if(polling)return;polling=true;try{const r=await fetch('/api/state');const s=await r.json();"
"if(!cfgLoaded&&s.tuning){applyCfg(s.tuning);cfgLoaded=true;}"
"setPill('act',s.active?'ok':'warn',`<b>${s.active?'ACTIVE':'IDLE'}</b>`);"
"setPill('ir',s.ir_active?'ok':'',`IR <b>${s.ir_active?'ON':'OFF'}</b>`);"
"setPill('et','',`ET <b>${s.et_hz.toFixed(1)} Hz</b>`);"
"setPill('ft',s.ft_hz>=5?'ok':'warn',`FT <b>${s.ft_hz.toFixed(1)} Hz</b>`);"
"setPill('osc','',`OSC <b>${s.osc_target}</b>`);"
"setPill('ipd','',`IPD <b>${s.ipd_mm.toFixed(1)} mm</b>`);"
"setPill('cam','',`Cam L/R/M <b>${s.frame_mean.map(x=>x.toFixed(0)).join('/')}</b>`);"
"setPill('feo','ok','<b>frameeyeosc linked</b>',!!s.frameeyeosc_detected);"
"const vals=["
"(s.open_l+s.open_r)/2,(s.left_x+s.right_x)/4+0.5,(s.left_y+s.right_y)/4+0.5,"
"s.jaw_open,s.mouth_close,(s.smile_l+s.smile_r)/2,"
"(s.frown_l+s.frown_r)/2,s.funnel,s.pucker,"
"Math.max(s.cheek_puff_l,s.cheek_puff_r),s.raw_tongue||0,s.tongue_out,(s.brow_l+s.brow_r)/4+0.5];"
"for(let i=0;i<vals.length;i++){meterRefs[i][0].style.width=pct(vals[i])+'%';meterRefs[i][1].textContent=vals[i].toFixed(2);}"
"if(!saving)document.getElementById('saveState').textContent='live';"
"}catch{document.getElementById('saveState').textContent='offline';}finally{polling=false;}}"
"poll();setInterval(poll,150);"
"</script></body></html>";

static void send_http(int fd, int code, const char *ctype, const char *body, size_t body_len)
{
    char hdr[384];
    const char *status = (code == 200) ? "200 OK" : (code == 404 ? "404 Not Found" : "400 Bad Request");
    int hlen = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 %s\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %zu\r\n"
        "Cache-Control: no-store\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Connection: close\r\n\r\n",
        status, ctype, body_len);
    if (hlen > 0) (void)!send(fd, hdr, (size_t)hlen, MSG_NOSIGNAL);
    size_t sent = 0;
    while (sent < body_len) {
        ssize_t n = send(fd, body + sent, body_len - sent, MSG_NOSIGNAL);
        if (n <= 0) break;
        sent += (size_t)n;
    }
}

static void handle_http_client(pico4e_web_ctx_t *ctx, int cfd)
{
    struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };
    setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    char req[8192];
    ssize_t tot = 0;
    while (tot < (ssize_t)sizeof(req) - 1) {
        ssize_t n = recv(cfd, req + tot, sizeof(req) - 1 - (size_t)tot, 0);
        if (n <= 0) break;
        tot += n;
        req[tot] = '\0';
        char *hend = strstr(req, "\r\n\r\n");
        if (hend) {
            /* Check Content-Length for POST bodies */
            size_t hdr_len = (size_t)(hend + 4 - req);
            size_t clen = 0;
            const char *cl = strcasestr(req, "Content-Length:");
            if (cl && cl < hend) clen = (size_t)strtoul(cl + 15, NULL, 10);
            if ((size_t)tot >= hdr_len + clen) break;
        }
    }
    if (tot <= 0) return;

    char method[16] = { 0 }, path[128] = { 0 };
    if (sscanf(req, "%15s %127s", method, path) != 2) return;
    char *body = strstr(req, "\r\n\r\n");
    if (body) body += 4;

    if (strcmp(method, "OPTIONS") == 0) {
        send_http(cfd, 200, "text/plain", "", 0);
        return;
    }

    if ((strcmp(method, "GET") == 0 || strcmp(method, "HEAD") == 0) &&
        (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0)) {
        bool head = (strcmp(method, "HEAD") == 0);
        send_http(cfd, 200, "text/html; charset=utf-8", head ? "" : PANEL_HTML, head ? 0 : sizeof(PANEL_HTML) - 1);
        return;
    }

    if (strcmp(method, "GET") == 0 && strcmp(path, "/api/state") == 0) {
        pico4e_live_snapshot_t s;
        pico4e_tuning_t t;
        pthread_mutex_lock(&ctx->mtx);
        s = ctx->snap;
        t = ctx->tuning;
        pthread_mutex_unlock(&ctx->mtx);

        char tbuf[4096], resp[6144];
        format_tuning_json(&t, tbuf, sizeof(tbuf));
        int n = snprintf(resp, sizeof(resp),
            "{"
            "\"active\":%s,\"ir_active\":%s,\"worker_streaming\":%s,"
            "\"frameeyeosc_detected\":%s,\"eye_active\":%s,\"face_active\":%s,"
            "\"osc_target\":\"%s\",\"ipd_mm\":%.2f,\"et_hz\":%.1f,\"ft_hz\":%.1f,"
            "\"frame_mean\":[%.1f,%.1f,%.1f],"
            "\"left_x\":%.3f,\"left_y\":%.3f,\"right_x\":%.3f,\"right_y\":%.3f,"
            "\"open_l\":%.3f,\"open_r\":%.3f,"
            "\"jaw_open\":%.3f,\"mouth_close\":%.3f,"
            "\"smile_l\":%.3f,\"smile_r\":%.3f,\"frown_l\":%.3f,\"frown_r\":%.3f,"
            "\"funnel\":%.3f,\"pucker\":%.3f,"
            "\"cheek_puff_l\":%.3f,\"cheek_puff_r\":%.3f,"
            "\"raw_tongue\":%.3f,\"tongue_out\":%.3f,\"brow_l\":%.3f,\"brow_r\":%.3f,"
            "\"tuning\":%s}",
            s.active ? "true" : "false",
            s.ir_active ? "true" : "false",
            s.worker_streaming ? "true" : "false",
            s.frameeyeosc_detected ? "true" : "false",
            s.eye_active ? "true" : "false",
            s.face_active ? "true" : "false",
            s.osc_target[0] ? s.osc_target : "none",
            s.ipd_mm, s.et_hz, s.ft_hz,
            s.frame_mean[0], s.frame_mean[1], s.frame_mean[2],
            s.left_x, s.left_y, s.right_x, s.right_y,
            s.open_l, s.open_r,
            s.jaw_open, s.mouth_close,
            s.smile_l, s.smile_r, s.frown_l, s.frown_r,
            s.funnel, s.pucker,
            s.cheek_puff_l, s.cheek_puff_r,
            s.raw_tongue, s.tongue_out, s.brow_l, s.brow_r,
            tbuf);
        if (n > 0) send_http(cfd, 200, "application/json", resp, (size_t)n);
        return;
    }

    if (strcmp(method, "POST") == 0 && strcmp(path, "/api/tuning") == 0) {
        pico4e_tuning_t t;
        pthread_mutex_lock(&ctx->mtx);
        if (body) json_parse_tuning(body, &ctx->tuning);
        t = ctx->tuning;
        pthread_mutex_unlock(&ctx->mtx);
        pico4e_tuning_save(&t, ctx->config_path);
        char tbuf[4096];
        size_t n = format_tuning_json(&t, tbuf, sizeof(tbuf));
        send_http(cfd, 200, "application/json", tbuf, n);
        return;
    }

    if (strcmp(method, "POST") == 0 && strcmp(path, "/api/calibrate-neutral") == 0) {
        pico4e_tuning_t t;
        pthread_mutex_lock(&ctx->mtx);
        if (ctx->snap.raw_bs_valid)
            pico4e_tuning_calibrate_neutral(&ctx->tuning, ctx->snap.raw_bs);
        t = ctx->tuning;
        pthread_mutex_unlock(&ctx->mtx);
        pico4e_tuning_save(&t, ctx->config_path);
        char tbuf[4096];
        size_t n = format_tuning_json(&t, tbuf, sizeof(tbuf));
        send_http(cfd, 200, "application/json", tbuf, n);
        return;
    }

    if (strcmp(method, "POST") == 0 && strcmp(path, "/api/clear-neutral") == 0) {
        pico4e_tuning_t t;
        pthread_mutex_lock(&ctx->mtx);
        pico4e_tuning_clear_neutral(&ctx->tuning);
        t = ctx->tuning;
        pthread_mutex_unlock(&ctx->mtx);
        pico4e_tuning_save(&t, ctx->config_path);
        char tbuf[4096];
        size_t n = format_tuning_json(&t, tbuf, sizeof(tbuf));
        send_http(cfd, 200, "application/json", tbuf, n);
        return;
    }

    if (strcmp(method, "POST") == 0 && strcmp(path, "/api/reset") == 0) {
        pico4e_tuning_t t;
        pthread_mutex_lock(&ctx->mtx);
        pico4e_tuning_defaults(&ctx->tuning);
        t = ctx->tuning;
        pthread_mutex_unlock(&ctx->mtx);
        pico4e_tuning_save(&t, ctx->config_path);
        char tbuf[4096];
        size_t n = format_tuning_json(&t, tbuf, sizeof(tbuf));
        send_http(cfd, 200, "application/json", tbuf, n);
        return;
    }

    send_http(cfd, 404, "text/plain", "not found\n", 10);
}

static void *web_thread_main(void *arg)
{
    pico4e_web_ctx_t *ctx = (pico4e_web_ctx_t *)arg;
    while (!ctx->stop) {
        struct pollfd pfd = { .fd = ctx->listen_fd, .events = POLLIN };
        int pr = poll(&pfd, 1, 200);
        if (pr <= 0) continue;
        int cfd = accept(ctx->listen_fd, NULL, NULL);
        if (cfd < 0) continue;
        handle_http_client(ctx, cfd);
        close(cfd);
    }
    return NULL;
}

int pico4e_web_start(pico4e_web_ctx_t *ctx, const char *config_path, uint16_t port)
{
    memset(ctx, 0, sizeof(*ctx));
    pthread_mutex_init(&ctx->mtx, NULL);
    ctx->listen_fd = -1;
    ctx->port = port;
    snprintf(ctx->config_path, sizeof(ctx->config_path), "%s",
             (config_path && config_path[0]) ? config_path : PICO4E_DEFAULT_TUNING_PATH);
    pico4e_tuning_load(&ctx->tuning, ctx->config_path);

    if (port == 0)
        return 0;

    int fd = socket(AF_INET6, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd >= 0) {
        int off = 0, on = 1;
        setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &off, sizeof(off));
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
        struct sockaddr_in6 addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin6_family = AF_INET6;
        addr.sin6_addr   = in6addr_any;
        addr.sin6_port   = htons(port);
        if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(fd, 8) < 0) {
            close(fd);
            fd = -1;
        }
    }
    if (fd < 0) {
        fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (fd < 0) return -1;
        int on = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
        struct sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family      = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port        = htons(port);
        if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(fd, 8) < 0) {
            close(fd);
            return -1;
        }
    }

    ctx->listen_fd = fd;
    ctx->stop = false;
    if (pthread_create(&ctx->thread, NULL, web_thread_main, ctx) != 0) {
        close(ctx->listen_fd);
        ctx->listen_fd = -1;
        return -1;
    }
    ctx->running = true;
    return 0;
}

void pico4e_web_stop(pico4e_web_ctx_t *ctx)
{
    if (!ctx) return;
    ctx->stop = true;
    if (ctx->running) {
        pthread_join(ctx->thread, NULL);
        ctx->running = false;
    }
    if (ctx->listen_fd >= 0) {
        close(ctx->listen_fd);
        ctx->listen_fd = -1;
    }
    pthread_mutex_destroy(&ctx->mtx);
}

void pico4e_web_get_tuning(pico4e_web_ctx_t *ctx, pico4e_tuning_t *out)
{
    pthread_mutex_lock(&ctx->mtx);
    *out = ctx->tuning;
    pthread_mutex_unlock(&ctx->mtx);
}

void pico4e_web_update_snapshot(pico4e_web_ctx_t *ctx, const pico4e_live_snapshot_t *snap)
{
    pthread_mutex_lock(&ctx->mtx);
    ctx->snap = *snap;
    pthread_mutex_unlock(&ctx->mtx);
}
