/* RaceEngine: faithful JS port of the game's CarMods + EcuStages build logic.
   Build order = CarMods.SLOTS, apply_effects semantics, EcuStages.apply with
   kit shortfalls, prune (fits_engine / suits / missing / conflicts), with_mod,
   remove, engine_back shelf restore, wrong_kit. No DOM dependencies. */
(function(root, factory){
  if (typeof module !== "undefined" && module.exports) module.exports = factory();
  else root.RaceEngine = factory();
})(typeof self !== "undefined" ? self : this, function(){
"use strict";
var HPW = 745.7, R2R = Math.PI * 2 / 60;
var MOD_SLOTS = ["swap","turbo","bov","manifold","downpipe","stack","intake","egr","throttle","exhaust","intercooler","wmi","injectors","head","internals","engine","valvetrain","cams","gearbox","drive","gearbuild","tcu","clutch","flywheel","wheels","tires","brakes","suspension","wheelie","weight"];
var ECU_IDS = ["ecu_stage1","ecu_stage2","ecu_stage3","ecu_stage4","ecu_stage5"];
var ECU_BOOST_ADD = [0.3,0.45,0.55,0.65,0.75];
var ECU_TORQUE_BOOSTED = [1.04,1.06,1.08,1.10,1.12];
var ECU_TORQUE_NA = [1.03,1.05,1.07,1.09,1.11];
var ECU_TORQUE_DIESEL = [1.10,1.15,1.20,1.24,1.28];
var ECU_SMOKE_DIESEL = [0.3,0.45,0.6,0.7,0.8];
var ECU_POPS_PETROL = [0.2,0.3,0.4,0.5,0.6];

function clone(o){ return o === undefined ? undefined : JSON.parse(JSON.stringify(o)); }
function cloneVal(v){ return (v === null || typeof v !== "object") ? v : clone(v); }
function clamp(v,a,b){ return Math.min(b, Math.max(a, v)); }
function isObj(v){ return v !== null && typeof v === "object" && !Array.isArray(v); }
function getPath(o,p){ return p.split(".").reduce(function(a,k){ return a == null ? a : a[k]; }, o); }
function setPath(o,p,v){
  var ks = p.split("."), cur = o;
  for (var i = 0; i < ks.length - 1; i++){
    if (!isObj(cur[ks[i]])) cur[ks[i]] = {};
    cur = cur[ks[i]];
  }
  cur[ks[ks.length - 1]] = v;
}
function sectionAbsent(d, path){
  var sec = path.split(".")[0];
  return (sec in d) && d[sec] === null;
}
function hermite(pts, x){
  if (!pts || !pts.length) return 0;
  if (x <= pts[0][0]) return pts[0][1];
  if (x >= pts[pts.length - 1][0]) return pts[pts.length - 1][1];
  var i = 0; while (i < pts.length - 2 && x > pts[i + 1][0]) i++;
  var p0 = pts[i], p1 = pts[i + 1], h = p1[0] - p0[0];
  function slope(j){
    if (j === 0) return (pts[1][1] - pts[0][1]) / (pts[1][0] - pts[0][0]);
    if (j === pts.length - 1) return (pts[j][1] - pts[j - 1][1]) / (pts[j][0] - pts[j - 1][0]);
    return (pts[j + 1][1] - pts[j - 1][1]) / (pts[j + 1][0] - pts[j - 1][0]);
  }
  var m0 = slope(i), m1 = slope(i + 1), t = (x - p0[0]) / h, t2 = t * t, t3 = t2 * t;
  return (2 * t3 - 3 * t2 + 1) * p0[1] + (t3 - 2 * t2 + t) * h * m0 + (-2 * t3 + 3 * t2) * p1[1] + (t3 - t2) * h * m1;
}
function interpLin(pts, x){
  if (!pts || !pts.length) return 1;
  if (x <= pts[0][0]) return Number(pts[0][1]);
  for (var i = 1; i < pts.length; i++){
    var a = pts[i - 1], b = pts[i];
    if (x <= b[0]){
      var den = Number(b[0]) - Number(a[0]);
      if (den === 0) return Number(b[1]);
      return Number(a[1]) + (Number(b[1]) - Number(a[1])) * (x - Number(a[0])) / den;
    }
  }
  return Number(pts[pts.length - 1][1]);
}
function shiftSpool(curve, shift){
  if (!curve || !curve.length || shift === 0) return curve;
  var peak = -Infinity;
  curve.forEach(function(p){ peak = Math.max(peak, Number(p[1])); });
  var top = curve.length - 1;
  for (var i = 0; i < curve.length; i++){
    if (Number(curve[i][1]) >= peak * 0.98){ top = i; break; }
  }
  var out = [];
  for (var i2 = 0; i2 < curve.length; i2++){
    var rpm = Number(curve[i2][0]), bar = Number(curve[i2][1]);
    if (i2 <= top && bar > 0) rpm += shift;
    if (out.length && rpm <= Number(out[out.length - 1][0]) + 1.0){
      if (i2 <= top) rpm = Number(out[out.length - 1][0]) + 1.0;
      else continue;
    }
    out.push([rpm, bar]);
  }
  return out;
}
function applyEffects(d, effects){
  if (!effects) return;
  var engine = d.engine || {};
  if ("turbo" in effects) d.turbo = cloneVal(effects.turbo);
  if ("torque_mult" in effects){
    var tm = effects.torque_mult;
    (engine.torque_curve || []).forEach(function(p){
      p[1] = Number(p[1]) * (typeof tm === "number" ? tm : interpLin(tm, Number(p[0])));
    });
  }
  if ("stretch" in effects){
    var st = effects.stretch;
    (engine.torque_curve || []).forEach(function(p){
      if (Number(p[0]) > Number(st[0])) p[0] = Number(st[0]) + (Number(p[0]) - Number(st[0])) * Number(st[1]);
    });
  }
  var turbo = d.turbo;
  if (isObj(turbo)){
    if ("boost_curve" in effects) turbo.boost_curve = cloneVal(effects.boost_curve);
    if ("boost_rpm_shift" in effects) turbo.boost_curve = shiftSpool(turbo.boost_curve || [], Number(effects.boost_rpm_shift));
    if ("boost_add" in effects){
      var peak = 0.01;
      (turbo.boost_curve || []).forEach(function(p){ peak = Math.max(peak, Number(p[1])); });
      (turbo.boost_curve || []).forEach(function(p){
        p[1] = Number(p[1]) + Number(effects.boost_add) * clamp(Number(p[1]) / peak, 0, 1);
      });
    }
  }
  var sets = effects.set || {};
  Object.keys(sets).forEach(function(path){
    if (path.indexOf(".") >= 0 && sectionAbsent(d, path)) return;
    setPath(d, path, cloneVal(sets[path]));
  });
  var adds = effects.add || {};
  Object.keys(adds).forEach(function(path){
    if (!sectionAbsent(d, path)) setPath(d, path, (Number(getPath(d, path)) || 0) + Number(adds[path]));
  });
  var muls = effects.mul || {};
  Object.keys(muls).forEach(function(path){
    if (!sectionAbsent(d, path)) setPath(d, path, (Number(getPath(d, path)) || 0) * Number(muls[path]));
  });
}
function findMod(catalog, id){
  for (var i = 0; i < catalog.length; i++) if (catalog[i] && catalog[i].id === id) return catalog[i];
  return null;
}
function fitsEngine(m, code){
  code = code || "";
  if (code !== "" && Array.isArray(m.not_engines) && m.not_engines.indexOf(code) >= 0) return false;
  if (Array.isArray(m.engines)) return code === "" || m.engines.indexOf(code) >= 0;
  var eng = m.engine || "";
  return eng === "" || eng === code;
}
function isSwapGearbox(m){
  if (!m) return false;
  if (m.gearbox_swap) return true;
  var sets = (m.effects && m.effects.set) || {};
  return ("transmission" in sets) || ("transmission.type" in sets) || ("transmission.gear_ratios" in sets);
}
function keepsHold(m){
  if (m.slot === "gearbuild") return true;
  if (m.slot !== "gearbox" || !isSwapGearbox(m)) return false;
  var sets = (m.effects && m.effects.set) || {};
  var t = sets.transmission;
  var kind = isObj(t) ? (t.type || "") : (sets["transmission.type"] || "");
  return kind === "dct" || kind === "automatic";
}
function heldOf(d){
  var t = isObj(d.transmission) ? d.transmission : {};
  return Number(t.clutch_max_torque_nm || 0);
}
function keepHold(d, held){
  var t = isObj(d.transmission) ? d.transmission : null;
  if (t && Number(t.clutch_max_torque_nm || 0) < held) t.clutch_max_torque_nm = held;
}
var FUEL_KEYS = ["injector_cc","fuel_limit_hp","fuel_limit_nm"];
function fuelOf(d){
  var en = isObj(d.engine) ? d.engine : {}, out = {};
  FUEL_KEYS.forEach(function(k){ if (Number(en[k]) > 0) out[k] = Number(en[k]); });
  return out;
}
function keepFuel(d, fed){
  var en = isObj(d.engine) ? d.engine : null;
  if (!en) return;
  Object.keys(fed).forEach(function(k){
    if ((k in en) && Number(en[k]) > 0 && Number(en[k]) < fed[k]) en[k] = fed[k];
  });
}
function peakBar(turbo){
  var peak = 0;
  if (isObj(turbo)) (turbo.boost_curve || []).forEach(function(p){ peak = Math.max(peak, Number(p[1]) || 0); });
  return peak;
}
function stockPeakHp(stock){
  var en = stock.engine || {};
  var tq = (en.torque_curve || []).slice().sort(function(a,b){ return a[0] - b[0]; });
  if (tq.length < 2) return 0;
  var turbo = isObj(stock.turbo) ? stock.turbo : null;
  var bp = turbo ? (turbo.boost_curve || []).slice().sort(function(a,b){ return a[0] - b[0]; }) : [];
  var eff = turbo ? Number(turbo.efficiency == null ? 0.8 : turbo.efficiency) : 0;
  var fuelKw = 0;
  if (en.fuel_limit_hp) fuelKw = Number(en.fuel_limit_hp) * HPW / 1000;
  else if (en.injector_cc) fuelKw = Number(en.injector_cc) * (en.cylinders || 4) * 0.9 / 5.62 * HPW / 1000;
  var fuelNm = Number(en.fuel_limit_nm || 0), capKw = Number(en.power_cap_hp || 0) * HPW / 1000;
  var idle = Number(en.idle_rpm || 900), limiter = Number(en.limiter_rpm || (en.redline_rpm || 7000) + 200);
  var best = 0;
  for (var rpm = idle; rpm <= limiter; rpm += 50){
    var b = turbo ? Math.max(hermite(bp, rpm), 0) : 0;
    var t = hermite(tq, rpm) * (1 + b * eff);
    if (fuelKw > 0) t = Math.min(t, fuelKw * 1000 / Math.max(rpm * R2R, 1));
    if (fuelNm > 0) t = Math.min(t, fuelNm);
    if (capKw > 0) t = Math.min(t, capKw * 1000 / Math.max(rpm * R2R, 1));
    best = Math.max(best, t * rpm * R2R / HPW);
  }
  return best;
}
/* ---- EcuStages.needs_of over a parts catalog ---- */
function ecuFits(part, engine){
  if (Array.isArray(part.engines)) return engine === "" || part.engines.indexOf(engine) >= 0;
  var e = part.engine || "";
  return e === "" || engine === "" || e === engine;
}
function ecuFuelsAsMuch(a, b){
  var sa = (a.effects && a.effects.set) || {}, sb = (b.effects && b.effects.set) || {};
  var keys = ["engine.injector_cc","engine.fuel_limit_hp"];
  for (var i = 0; i < keys.length; i++){
    if (keys[i] in sb) return (keys[i] in sa) && Number(sa[keys[i]]) >= Number(sb[keys[i]]);
  }
  return false;
}
function ecuAsLow(part, named){
  var sets = (part.effects && part.effects.set) || {};
  if (!("engine.compression" in sets)) return false;
  var nsets = (named.effects && named.effects.set) || {};
  var want = Number(("engine.compression" in nsets) ? nsets["engine.compression"] : 9.5);
  return Number(sets["engine.compression"]) <= Math.max(want, 10.5) + 0.01;
}
function stacksOf(parts, engine){
  var out = [];
  parts.forEach(function(p){ if (p.slot === "stack" && ecuFits(p, engine)) out.push(p.id); });
  return out;
}
function manualsOf(parts){
  var out = [];
  parts.forEach(function(p){
    var sets = (p.effects && p.effects.set) || {};
    var t = sets.transmission;
    if (p.slot === "gearbox" && isObj(t) && t.type === "manual") out.push(p.id);
  });
  return out;
}
function offersSlot(parts, slot, engine){
  return parts.some(function(p){ return p.slot === slot && ecuFits(p, engine); });
}
function needsOfEcu(parts, kit, boosted){
  var groups = [];
  var named = kit.needs || [];
  var kitEngine = kit.engine || "";
  if (kitEngine === "" && Array.isArray(kit.engines) && kit.engines.length === 1) kitEngine = String(kit.engines[0]);
  if (!named.length){
    if (!boosted) return groups;
    var pipe = offersSlot(parts, "downpipe", kitEngine) ? "downpipe" : "exhaust";
    [pipe, "intercooler"].forEach(function(slot){
      var g = [];
      parts.forEach(function(p){ if (p.slot === slot && ecuFits(p, kitEngine)) g.push(p.id); });
      if (g.length){
        if (slot === pipe) g = g.concat(stacksOf(parts, kitEngine));
        groups.push(g);
      }
    });
    return groups;
  }
  named.forEach(function(n){
    var nid = String(n), nm = findMod(parts, nid);
    if (!nm) return;
    var g = [nid], slot = nm.slot || "";
    if (["injectors","exhaust","downpipe","intercooler","internals"].indexOf(slot) >= 0){
      parts.forEach(function(p){
        if (p.id === nid || p.slot !== slot || !ecuFits(p, kitEngine)) return;
        if (slot === "injectors" && !ecuFuelsAsMuch(p, nm)) return;
        if (slot === "internals" && !ecuAsLow(p, nm) && (p.does_for || []).indexOf(nid) < 0) return;
        g.push(p.id);
      });
    }
    if (slot === "exhaust" || slot === "downpipe") g = g.concat(stacksOf(parts, kitEngine));
    if (slot === "tcu") g = g.concat(manualsOf(parts));
    groups.push(g);
  });
  return groups;
}
/* ---- EcuStages.apply ---- */
function ecuApply(stock, d, applied, catalog){
  var en = isObj(d.engine) ? d.engine : (d.engine = {});
  var stage = 0;
  applied.forEach(function(id){
    var m = findMod(catalog, id);
    if (m) stage = Math.max(stage, Number(m.ecu_stage || 0));
  });
  en.ecu_stage = stage;
  var shortOf = [];
  var boosted = isObj(d.turbo);
  var diesel = en.fuel === "diesel";
  var factoryBoosted = ("factory_turbo" in en) ? !!en.factory_turbo : isObj(stock.turbo);
  var stockPeak = ("factory_boost_bar" in en) ? Number(en.factory_boost_bar) : peakBar(stock.turbo);
  var kit = null;
  applied.forEach(function(id){
    var m = findMod(catalog, id);
    if (m && m.slot === "turbo") kit = m;
  });
  if (stage >= 1){
    var k = stage - 1;
    var table = diesel ? ECU_TORQUE_DIESEL : (boosted ? ECU_TORQUE_BOOSTED : ECU_TORQUE_NA);
    var mult = table[k];
    var need = kit ? Number(kit.stage || 0) : 0;
    if (need >= 1) mult = stage >= need ? table[k] / table[need - 1] : 1.0;
    applyEffects(d, { torque_mult: mult });
    if (boosted){
      var named = (kit && kit.needs) || [];
      applied.forEach(function(pid){
        var pm = findMod(catalog, pid);
        if (!pm || pm.slot !== "internals") return;
        var tm = (pm.effects && ("torque_mult" in pm.effects)) ? pm.effects.torque_mult : 1.0;
        if (typeof tm === "number" && tm < 1){
          var kitNeeds = named.some(function(n){
            var nm2 = findMod(catalog, String(n));
            return nm2 && nm2.slot === "internals";
          });
          applyEffects(d, { torque_mult: (kitNeeds ? 1.0 : 1.02) / tm });
        }
      });
      if (!kit){
        var blower = d.turbo.type === "supercharger";
        applyEffects(d, { boost_add: ECU_BOOST_ADD[k] * (blower ? 0.2 : 1.0) });
      }
    }
    var launch = isObj(d.launch) ? d.launch : {};
    launch.two_step = true;
    var audio = isObj(d.audio) ? d.audio : {};
    if (diesel){
      if (!("hardcut_ms" in launch)) launch.hardcut_ms = 70;
      audio.cut_bang = Math.max(Number(audio.cut_bang || 0), 1.3);
      var soot = ECU_SMOKE_DIESEL[k] - ((need >= 1 && stage >= need) ? ECU_SMOKE_DIESEL[need - 1] : (need >= 1 ? ECU_SMOKE_DIESEL[k] : 0));
      en.smoke = Math.min(Number(en.smoke || 0) + soot, 1.0);
    } else {
      audio.pops = Math.min(Number(audio.pops || 0) + ECU_POPS_PETROL[k], 1.0);
      if (boosted && stage >= 3) audio.backfire = 1.0;
    }
    if (boosted){
      var t = d.turbo;
      t.antilag_bar = stage >= 4 ? Math.max(Number(t.antilag_bar || 0), 0.8) : 0.0;
      audio.turbo = Number(audio.turbo || 0) + 0.2;
    }
    d.launch = launch;
    d.audio = audio;
  }
  if (kit && boosted){
    var t2 = d.turbo;
    var peak = peakBar(t2);
    var cap = Infinity;
    var need2 = Number(kit.stage || 0);
    var kitStage = (factoryBoosted || stage >= 4) ? stage : 0;
    if (need2 > kitStage){
      var floorBar = Math.max(stockPeak, 0.4);
      cap = floorBar + Math.max(peak - floorBar, 0) * kitStage / need2;
      shortOf.push({ kind: "stage", stage: need2, part: kit.id });
    }
    var pulley = factoryBoosted && t2.type === "supercharger";
    needsOfEcu(catalog, kit, factoryBoosted).forEach(function(group){
      var met = group.some(function(a){ return applied.indexOf(a) >= 0; });
      if (met) return;
      var needId = group[0];
      var nm = findMod(catalog, needId);
      var nmSlot = nm ? (nm.slot || "") : "";
      if (pulley && ["exhaust","downpipe","intercooler"].indexOf(nmSlot) >= 0) return;
      if (nmSlot === "internals"){
        cap = Math.min(cap, Math.max(stockPeak, 0.4) + 0.5);
        shortOf.push({ kind: "internals", part: needId });
      } else if (nmSlot === "exhaust" || nmSlot === "downpipe"){
        applyEffects(d, { boost_rpm_shift: 350, torque_mult: 0.97 });
        shortOf.push({ kind: "exhaust", part: needId });
      } else if (nmSlot === "intercooler"){
        t2.efficiency = Math.max(Number(t2.efficiency == null ? 0.8 : t2.efficiency) - 0.06, 0.3);
        shortOf.push({ kind: "intercooler", part: needId });
      } else if (nmSlot === "injectors"){
        if (!("fuel_limit_hp" in en) && !(Number(en.injector_cc) > 0)) en.fuel_limit_hp = stockPeakHp(stock) * 1.35;
        shortOf.push({ kind: "injectors", part: needId });
      } else {
        shortOf.push({ kind: "other", part: needId });
      }
    });
    if (cap < peak){
      (t2.boost_curve || []).forEach(function(p){ p[1] = Math.min(Number(p[1]), cap); });
      shortOf.forEach(function(s){ if (s.kind === "stage" || s.kind === "internals") s.bar = cap; });
    }
  }
  en.short_of = shortOf;
  d.engine = en;
}
/* CarTune limiter bake: truncate the torque curve at the old limiter and
   append the game's falling points (+250 ×0.93, +500 ×0.85, +750 ×0.76). */
var LIMITER_FALL = [0.93, 0.85, 0.76];
function bakeLimiterCurve(pts, ownLimiter, addRpm){
  if (!pts || !pts.length || !(addRpm > 0)) return pts;
  var at = hermite(pts, ownLimiter);
  var out = [];
  pts.forEach(function(p){ if (Number(p[0]) < ownLimiter - 1) out.push([Number(p[0]), Number(p[1])]); });
  out.push([ownLimiter, at]);
  for (var k = 0; k < LIMITER_FALL.length; k++) out.push([ownLimiter + 250 * (k + 1), at * LIMITER_FALL[k]]);
  return out;
}
/* ---- CarMods.build ---- */
function buildSpec(baseCar, selectedIds){
  var catalog = baseCar.mods || [];
  var d = clone(baseCar);
  delete d.mods;
  var applied = [];
  MOD_SLOTS.forEach(function(slot){
    (selectedIds || []).forEach(function(id){
      var m = findMod(catalog, id);
      if (!m || m.slot !== slot) return;
      var curCode = (d.engine && d.engine.code) || "";
      if (!fitsEngine(m, curCode)) return;
      var fed = slot === "injectors" ? fuelOf(d) : {};
      var held = keepsHold(m) ? heldOf(d) : 0;
      applyEffects(d, m.effects || {});
      if (slot === "injectors") keepFuel(d, fed);
      if (held > 0) keepHold(d, held);
      applied.push(id);
    });
  });
  ecuApply(baseCar, d, applied, catalog);
  var en = d.engine || {}, tr = d.transmission || {};
  var ctx = {
    engineCode: en.code || (String(en.displacement_l || 0) + " " + (en.layout || "")),
    hasTurbo: isObj(d.turbo),
    supercharged: isObj(d.turbo) && d.turbo.type === "supercharger",
    diesel: en.fuel === "diesel",
    carburetted: String(en.valvetrain || "").toLowerCase().indexOf("carburettor") >= 0,
    automatic: tr.type === "automatic",
    selfShifting: tr.type === "automatic" || tr.type === "dct",
    drive: (d.chassis || {}).drive || "",
    gearboxVariant: "",
    installed: applied
  };
  applied.forEach(function(id){
    var m = findMod(catalog, id);
    if (m && m.slot === "gearbox" && isSwapGearbox(m)) ctx.gearboxVariant = id;
  });
  return { spec: d, applied: applied, ctx: ctx };
}
/* ---- CarMods helpers: conflicts / suits / missing / prune / with / remove ---- */
function conflictsMods(catalog, a, b){
  var ma = findMod(catalog, a), mb = findMod(catalog, b);
  if (!ma || !mb) return false;
  if ((ma.excludes || []).indexOf(b) >= 0 || (mb.excludes || []).indexOf(a) >= 0) return true;
  return (ma.excludes_slots || []).indexOf(mb.slot || "") >= 0 || (mb.excludes_slots || []).indexOf(ma.slot || "") >= 0;
}
function atmoOnly(m){
  if (m.atmo_only) return true;
  if (isObj(m.icon) && m.icon.kind === "itb") return true;
  var sets = (m.effects && m.effects.set) || {};
  if (sets["engine.induction"] === "itb") return true;
  return m.slot === "internals" && Number(sets["engine.compression"] || 0) > 10.5 + 0.01;
}
function isConverterMod(m){
  if (!m) return false;
  if (m.converter) return true;
  var sets = (m.effects && m.effects.set) || {};
  for (var k in sets) if (String(k).indexOf("transmission.converter") === 0) return true;
  return String(m.name || "").toLowerCase().indexOf("converter") >= 0;
}
function targetOfDrive(m){
  if (!m) return "";
  if ("drive" in m) return String(m.drive || "");
  var sets = (m.effects && m.effects.set) || {};
  return String(sets["chassis.drive"] || "");
}
function suitsMod(m, ctx){
  var slot = m.slot || "";
  var needsTurbo = slot === "intercooler" || slot === "bov" || !!m.turbo_only;
  if (needsTurbo && !ctx.hasTurbo) return false;
  if (ctx.hasTurbo && !ctx.diesel && atmoOnly(m)) return false;
  if (ctx.supercharged && ctx.carburetted && (slot === "intercooler" || slot === "intake")) return false;
  if (m.turbo_only && ctx.supercharged) return false;
  if (m.na_only && ctx.hasTurbo && !ctx.supercharged) return false;
  if (m.diesel_only && !ctx.diesel) return false;
  if (("for_gearbox" in m) && String(m.for_gearbox == null ? "" : m.for_gearbox) !== ctx.gearboxVariant) return false;
  if (slot === "clutch"){
    if (isConverterMod(m)){ if (!ctx.automatic) return false; }
    else if (ctx.selfShifting) return false;
  }
  if (slot === "flywheel" && ctx.selfShifting) return false;
  if (slot === "gearbuild" && !ctx.selfShifting) return false;
  if (slot === "drive" && !(ctx.installed.indexOf(m.id) >= 0 || ctx.drive !== targetOfDrive(m))) return false;
  if (slot === "tcu" && !ctx.selfShifting) return false;
  return !(slot === "bov" && (ctx.supercharged || (ctx.diesel && !m.diesel_only)));
}
function suitsReason(m, ctx){
  var slot = m.slot || "";
  var needsTurbo = slot === "intercooler" || slot === "bov" || !!m.turbo_only;
  if (needsTurbo && !ctx.hasTurbo) return "Butuh turbo/supercharger terpasang dulu (slot Boost).";
  if (ctx.hasTurbo && !ctx.diesel && atmoOnly(m)) return "Part khusus mesin NA — tidak cocok dengan mesin berturbo ini.";
  if (ctx.supercharged && ctx.carburetted && (slot === "intercooler" || slot === "intake")) return "Tidak cocok dengan blower karburator ini.";
  if (m.turbo_only && ctx.supercharged) return "Khusus manifold turbo, bukan untuk supercharger.";
  if (m.na_only && ctx.hasTurbo && !ctx.supercharged) return "Khusus NA — tidak cocok selama turbo terpasang.";
  if (m.diesel_only && !ctx.diesel) return "Khusus diesel.";
  if (("for_gearbox" in m) && String(m.for_gearbox == null ? "" : m.for_gearbox) !== ctx.gearboxVariant)
    return "Untuk gearbox " + (m.for_gearbox ? "'" + m.for_gearbox + "'" : "lain") + " — pasang gearbox varian itu dulu.";
  if (slot === "clutch"){
    if (isConverterMod(m) && !ctx.automatic) return "Torque converter hanya untuk gearbox automatic.";
    if (!isConverterMod(m) && ctx.selfShifting) return "Clutch manual tidak dipakai di gearbox self-shifting ini.";
  }
  if (slot === "flywheel" && ctx.selfShifting) return "Flywheel tidak dipakai di gearbox self-shifting ini.";
  if (slot === "gearbuild" && !ctx.selfShifting) return "Gearbox build hanya untuk automatic/DCT.";
  if (slot === "drive" && !(ctx.installed.indexOf(m.id) >= 0 || ctx.drive !== targetOfDrive(m))) return "Drive sudah " + targetOfDrive(m) + ".";
  if (slot === "tcu" && !ctx.selfShifting) return "Software gearbox hanya untuk automatic/DCT.";
  if (slot === "bov" && ctx.supercharged) return "Supercharger tidak memakai blow-off valve.";
  if (slot === "bov" && ctx.diesel && !m.diesel_only) return "Di diesel hanya blow-off khusus diesel yang cocok.";
  return "";
}
function anyGroupsOf(m){
  var out = [];
  if (Array.isArray(m.requires_any) && m.requires_any.length) out.push(m.requires_any);
  (m.requires_groups || []).forEach(function(g){ if (Array.isArray(g) && g.length) out.push(g); });
  return out;
}
function modName(catalog, id){
  var m = findMod(catalog, id);
  return m ? (m.name || id) : id;
}
function missingParts(catalog, currentIds, m){
  var out = [];
  (m.requires || []).forEach(function(req){
    if (currentIds.indexOf(String(req)) < 0) out.push(modName(catalog, String(req)));
  });
  anyGroupsOf(m).forEach(function(group){
    var met = group.some(function(a){ return currentIds.indexOf(String(a)) >= 0; });
    if (!met) out.push(group.map(function(a){ return modName(catalog, String(a)); }).join(" atau "));
  });
  return out;
}
function pruneIds(baseCar, ids){
  var catalog = baseCar.mods || [];
  var out = (ids || []).slice();
  for (var pass = 0; pass < 6; pass++){
    var built = buildSpec(baseCar, out);
    var keep = [];
    out.forEach(function(id){
      var m = findMod(catalog, id);
      if (!m) return;
      var clash = keep.some(function(other){ return conflictsMods(catalog, id, other); });
      if (!clash && fitsEngine(m, built.ctx.engineCode) && missingParts(catalog, out, m).length === 0 && suitsMod(m, built.ctx)) keep.push(id);
    });
    if (keep.length === out.length && keep.every(function(v, i){ return v === out[i]; })) break;
    out = keep;
  }
  return out;
}
function withModIds(baseCar, currentIds, modId){
  var catalog = baseCar.mods || [];
  var m = findMod(catalog, modId);
  var slot = m ? (m.slot || "") : "";
  var out = [];
  (currentIds || []).forEach(function(id){
    var om = findMod(catalog, id);
    var oslot = om ? (om.slot || "") : "";
    if (oslot !== slot && !conflictsMods(catalog, id, modId)) out.push(id);
  });
  out.push(modId);
  return pruneIds(baseCar, out);
}
function removeModIds(baseCar, currentIds, modId){
  return pruneIds(baseCar, (currentIds || []).filter(function(id){ return id !== modId; }));
}
function engineBackIds(baseCar, beforeIds, afterIds, shelfIds){
  if (!shelfIds || !shelfIds.length) return afterIds;
  var catalog = baseCar.mods || [];
  var built = buildSpec(baseCar, afterIds);
  var was = buildSpec(baseCar, beforeIds);
  var engineIn = built.ctx.engineCode !== was.ctx.engineCode;
  var boxIn = built.ctx.gearboxVariant !== was.ctx.gearboxVariant;
  if (!engineIn && !boxIn) return afterIds;
  var out = afterIds.slice();
  shelfIds.forEach(function(id){
    var m = findMod(catalog, id);
    if (!m || out.indexOf(id) >= 0) return;
    var enginePart = engineIn && (Array.isArray(m.engines) || String(m.engine || "") !== "") && fitsEngine(m, built.ctx.engineCode);
    var boxPart = boxIn && ("for_gearbox" in m) && String(m.for_gearbox == null ? "" : m.for_gearbox) === built.ctx.gearboxVariant;
    if (!enginePart && !boxPart) return;
    var free = out.every(function(other){
      var om = findMod(catalog, other);
      return om && om.slot !== m.slot && !conflictsMods(catalog, id, other);
    });
    if (free) out.push(id);
  });
  return pruneIds(baseCar, out);
}
function slotMapFromIds(catalog, ids){
  var map = {};
  (ids || []).forEach(function(id){
    var m = findMod(catalog, id);
    if (m) map[m.slot || ""] = id;
  });
  return map;
}
/* ---- EcuStages.wrong_kit ---- */
function engineInIds(catalog, stockCode, currentIds){
  for (var i = 0; i < currentIds.length; i++){
    var p = findMod(catalog, currentIds[i]);
    if (p && p.slot === "swap"){
      var sets = (p.effects && p.effects.set) || {};
      if (isObj(sets.engine)) return String(sets.engine.code || stockCode);
      return String(sets["engine.code"] || stockCode);
    }
  }
  return stockCode;
}
function factoryTurboInIds(catalog, stock, currentIds){
  for (var i = 0; i < currentIds.length; i++){
    var p = findMod(catalog, currentIds[i]);
    if (p && p.slot === "swap"){
      var sets = (p.effects && p.effects.set) || {};
      if (isObj(sets.engine) && ("factory_turbo" in sets.engine)) return !!sets.engine.factory_turbo;
    }
  }
  return isObj(stock.turbo);
}
function mapIdFor(catalog, stage, engineCode){
  var own = ECU_IDS[clamp(stage, 1, ECU_IDS.length) - 1];
  var swapped = "sw_" + engineCode + "_" + own;
  return (engineCode !== "" && findMod(catalog, swapped)) ? swapped : own;
}
function wrongKit(baseCar, currentIds, m){
  var catalog = baseCar.mods || [];
  var stage = Number(m.ecu_stage || 0);
  if (stage <= 0) return "";
  var kit = null;
  currentIds.forEach(function(id){
    var p = findMod(catalog, id);
    if (p && p.slot === "turbo") kit = p;
  });
  var stockCode = (baseCar.engine && baseCar.engine.code) || "";
  var code = engineInIds(catalog, stockCode, currentIds);
  var boosted = factoryTurboInIds(catalog, baseCar, currentIds);
  var right = 1;
  if (kit) right = boosted ? Number(kit.stage || 3) : 4;
  if (stage === right || (!kit && boosted && stage === 2)) return "";
  if (!kit && !boosted && stage === 4) return "";
  var id = mapIdFor(catalog, right, code);
  return findMod(catalog, id) ? id : "-";
}
function lockReason(baseCar, currentIds, builtCtx, m){
  var catalog = baseCar.mods || [];
  var parts = [];
  var missing = missingParts(catalog, currentIds, m);
  if (missing.length) parts.push("Butuh: " + missing.join(", ") + ".");
  if (m.slot === "engine"){
    var right = wrongKit(baseCar, currentIds, m);
    if (right !== ""){
      parts.push("Map ditulis untuk satu turbo — bukan untuk turbo yang terpasang." + (right !== "-" ? " Map yang benar: " + modName(catalog, right) + "." : ""));
    }
  }
  var sr = suitsReason(m, builtCtx);
  if (sr) parts.push(sr);
  return parts.join(" ");
}
return {
  MOD_SLOTS: MOD_SLOTS,
  buildSpec: buildSpec,
  pruneIds: pruneIds,
  withModIds: withModIds,
  removeModIds: removeModIds,
  engineBackIds: engineBackIds,
  slotMapFromIds: slotMapFromIds,
  fitsEngine: fitsEngine,
  findMod: findMod,
  conflictsMods: conflictsMods,
  suitsMod: suitsMod,
  lockReason: lockReason,
  wrongKit: wrongKit,
  applyEffects: applyEffects,
  stockPeakHp: stockPeakHp,
  bakeLimiterCurve: bakeLimiterCurve
};
});
