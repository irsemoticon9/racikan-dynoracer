/* RaceSim: quarter-mile estimator ported from the game's VehicleSim core
   (boost spool lag, limiter/foot logic, clutch & torque-converter driveline
   solves, tyre slip/load transfer, game shift points) driven by an ideal
   drag driver: full throttle, clutch dump at the set launch rpm, shifts at
   the game's computed shift points. Runs at 480 Hz (game uses 960 Hz).
   CarTune geared/baked transforms (gear factors, final drive, tyre
   pressure, ride height/damping, limiter bake, boost-by-gear) are applied
   to the built spec first, mirroring CarTune.geared()/_bake_tuning(). */
(function(root, factory){
  if (typeof module !== "undefined" && module.exports) module.exports = factory();
  else root.RaceSim = factory();
})(typeof self !== "undefined" ? self : this, function(){
"use strict";
var R2R = Math.PI * 2 / 60, RADS_TO_RPM = 60 / (Math.PI * 2);
var GRAV = 9.81, AIR_DENSITY = 1.2, SLIP_REF_SPEED = 2.0;
var PEDAL_RATE = 8.0, LIMITER_HYSTERESIS_RPM = 220, LIMITER_MAX_CUT_S = 0.04;
var LIMITER_MIN_FIRE_S = 0.02, LIMITER_OVERSHOOT_RPM = 40;
var LIMITER_HARD_HYST_RPM = 900, LIMITER_HARD_CUT_S = 0.2;
var IGNITION_CUT_K = 0.55, FUEL_CUT_K = 1.3;
var LAUNCH_BOUNCE_RPM = 700, HARDCUT_DROP = [150, 450];
var FOOT_HOLD_RPM = 250, AWD_LOAD_FACTOR = 0.93;
var AUTO_SHIFT_TORQUE = 0.55, DCT_SHIFT_TORQUE = 0.3;
var LOCKUP_SPEED_RATIO = 0.9, LOCKUP_OPEN_IDLE = 1.1;
var ALS_MIN_RPM_SHARE = 0.4;
var LINE_BOOST_SHARE = 0.85, FUEL_DUMP_BOOST = 0.4;
var WHEELIE_RATE = 60, WHEELIE_FALL = 24, WHEELIE_LIFT_DEG = 8;
var DT = 1 / 480, QUARTER_M = 402.336;

function clamp(v, a, b){ return Math.min(b, Math.max(a, v)); }
function lerp(a, b, t){ return a + (b - a) * t; }
function smoothstep(a, b, x){ var t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); }
function clone(o){ return o === undefined ? undefined : JSON.parse(JSON.stringify(o)); }
function isObj(v){ return v !== null && typeof v === "object" && !Array.isArray(v); }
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
function tyreGrip(p, muPeak){
  var gain = muPeak < 1.6 ? 0.04 : (muPeak < 2.2 ? 0.05 : 0.06);
  var u = (p - 0.8) / 0.2;
  return 1 + gain * (1 - u * u);
}
function transferTau(d){
  return d < 0.5 ? lerp(0.02, 0.04, d * 2) : lerp(0.04, 0.08, (d - 0.5) * 2);
}

function prepare(specIn, tune){
  var d = clone(specIn);
  var en = d.engine || {}, tr = d.transmission || {}, ti = d.tires || {}, ch = d.chassis || {};
  // Gear factors with game _clamp_gears rules (0.75–1.25× stock, next ≤ prev×0.97).
  var ratios = (tr.gear_ratios || []).slice();
  var fac = tune.gearFactors || [];
  if (fac.length === ratios.length && ratios.length){
    var eff = ratios.map(function(r, i){ return clamp(r * (fac[i] == null ? 1 : fac[i]), r * 0.75, r * 1.25); });
    for (var i = 1; i < eff.length; i++) eff[i] = Math.min(eff[i], eff[i - 1] * 0.97);
    tr.gear_ratios = eff;
    ratios = eff;
  }
  if (tune.finalDrive) tr.final_drive = tune.finalDrive;
  // Limiter bake (CarTune._bake_tuning), curve truncated at old limiter.
  var tq = (en.torque_curve || []).slice().sort(function(a, b){ return a[0] - b[0]; });
  var ownLimiter = en.limiter_rpm || (en.redline_rpm || 7000) + 200;
  var rev = tune.revAddEff || 0;
  if (rev > 0){
    var at = hermite(tq, ownLimiter);
    var ntq = [];
    tq.forEach(function(p){ if (p[0] < ownLimiter - 1) ntq.push([p[0], p[1]]); });
    ntq.push([ownLimiter, at]);
    [0.93, 0.85, 0.76].forEach(function(f, k){ ntq.push([ownLimiter + 250 * (k + 1), at * f]); });
    tq = ntq;
    en.torque_curve = tq;
    en.limiter_rpm = ownLimiter + rev;
    en.redline_rpm = (en.redline_rpm || ownLimiter - 200) + rev;
  }
  var limiter = en.limiter_rpm || ownLimiter;
  // Boost by gear (gated upstream; shares clamped 0.4–1, empty = all 1.0).
  if (isObj(d.turbo) && tune.boostGears && tune.boostGears.length){
    d.turbo.boost_by_gear = tune.boostGears.map(function(v){ return clamp(Number(v) / 100, 0.4, 1); });
  }
  if (isObj(d.turbo) && tune.antilagBar != null) d.turbo.antilag_bar = tune.antilagBar;
  // Launch flash enables two-step on the spec (CarSpec.with_flashes).
  if (tune.twoStepEff && isObj(d.launch)) d.launch.two_step = true;
  // Tyre pressure bake.
  var muPeak = ti.mu_peak == null ? 1.1 : ti.mu_peak;
  var gripK = tyreGrip(tune.tyreP == null ? 1 : tune.tyreP, muPeak);
  var radius = (ti.radius_m == null ? 0.32 : ti.radius_m) * (1 - 0.015 * (1 - (tune.tyreP == null ? 1 : tune.tyreP)));
  var rolling = (ch.rolling_resistance == null ? 0.013 : ch.rolling_resistance) * (1 + 0.8 * (1 - (tune.tyreP == null ? 1 : tune.tyreP)));
  // Ride height / damping bake (single ride value, front = rear).
  var cg = ch.cg_height_m == null ? 0.5 : ch.cg_height_m;
  var dragCd = ch.drag_cd == null ? 0.33 : ch.drag_cd;
  var tau = ch.transfer_tau == null ? 0.04 : ch.transfer_tau;
  var rideMm = tune.rideMm || 0;
  if (tune.adjustable && rideMm !== 0){
    cg += rideMm / 1000;
    dragCd *= (1 + 0.0004 * rideMm);
    tau = transferTau(tune.damping == null ? 0.5 : tune.damping);
  }
  var fr = en.friction_nm || [(en.displacement_l || 2) * 8, (en.displacement_l || 2) * 3.5];
  var turbo = isObj(d.turbo) ? d.turbo : null;
  var bp = turbo ? (turbo.boost_curve || []).slice().sort(function(a, b){ return a[0] - b[0]; }) : [];
  var conv = tr.converter || {};
  var spec = {
    mass: ch.mass_kg == null ? 1400 : ch.mass_kg,
    weightRear: ch.weight_rear == null ? 0.5 : ch.weight_rear,
    cg: cg, wheelbase: ch.wheelbase_m == null ? 2.6 : ch.wheelbase_m,
    drive: ((ch.drive || "RWD") + "").toUpperCase(),
    awdShare: ((ch.drive || "RWD") + "").toUpperCase() === "AWD" ? clamp(Number(ch.awd_rear_share || 0), 0, 1) : 0,
    dragCd: dragCd, frontal: ch.frontal_area_m2 == null ? 2.0 : ch.frontal_area_m2,
    rolling: rolling, downforceCla: ch.downforce_cla || 0, transferTau: tau,
    wheelieBars: !!ch.wheelie_bars,
    wheelieG: ch.wheelie_g == null ? (1 - (ch.weight_rear == null ? 0.5 : ch.weight_rear)) * (ch.wheelbase_m == null ? 2.6 : ch.wheelbase_m) / Math.max(cg, 0.05) : ch.wheelie_g,
    idle: en.idle_rpm || 900, redline: en.redline_rpm || limiter - 200, limiter: limiter,
    inertiaE: en.inertia_kgm2 == null ? 0.15 : en.inertia_kgm2,
    frictionBase: fr[0], frictionPerK: fr[1],
    cylinders: en.cylinders || 4, diesel: en.fuel === "diesel",
    lumpy: clamp(Number(en.lumpy_idle || 0), 0, 1),
    exhaustPops: clamp(Number((d.audio || {}).pops || 0), 0, 1),
    limiterHard: tune.limiterHard != null ? clamp(tune.limiterHard, 0, 1) : clamp(Number(en.limiter_hard == null ? 0.5 : en.limiter_hard), 0, 1),
    tq: tq, bp: bp,
    hasTurbo: !!turbo, boostEff: turbo ? (turbo.efficiency == null ? 0.8 : turbo.efficiency) : 0,
    spool: turbo ? Math.max(Number(turbo.spool_time_s == null ? 0.5 : turbo.spool_time_s), 0.01) : 0.5,
    antilagBar: turbo ? Number(turbo.antilag_bar || 0) : 0,
    supercharged: turbo ? turbo.type === "supercharger" : false,
    boostGears: turbo ? (turbo.boost_by_gear || []) : [],
    fuelKw: en.fuel_limit_hp ? en.fuel_limit_hp * 745.7 / 1000 : (en.injector_cc ? en.injector_cc * (en.cylinders || 4) * 0.9 / 5.62 * 745.7 / 1000 : 0),
    fuelNm: Number(en.fuel_limit_nm || 0), capKw: Number(en.power_cap_hp || 0) * 745.7 / 1000,
    ratios: ratios, finalDrive: tr.final_drive || 3.7,
    gearPower: tr.gear_power || [],
    eta: tr.efficiency == null ? 0.88 : tr.efficiency,
    shiftTime: tr.shift_time_s == null ? 0.3 : tr.shift_time_s,
    clutchEngage: tr.clutch_engage_s == null ? 0.08 : tr.clutch_engage_s,
    launchClutchS: tr.launch_clutch_s == null ? 0.14 : tr.launch_clutch_s,
    clutchMax: tr.clutch_max_torque_nm == null ? 400 : tr.clutch_max_torque_nm,
    dogBox: !!tr.dog_box,
    roadShiftFactor: tr.road_shift_factor == null ? 1 : tr.road_shift_factor,
    automatic: tr.type === "automatic", dct: tr.type === "dct",
    autoShiftRpm: Number(tr.auto_shift_rpm || 0), autoShiftRpms: tr.auto_shift_rpms || [],
    convStall: conv.stall_rpm == null ? 2300 : conv.stall_rpm,
    convRatio: conv.torque_ratio == null ? 1.8 : conv.torque_ratio,
    lockupGear: conv.lockup_gear == null ? 2 : conv.lockup_gear,
    launchSlip: tr.launch_slip_factor == null ? 0.95 : tr.launch_slip_factor,
    radius: radius, inertiaW: ti.driven_inertia_kgm2 == null ? 2 : ti.driven_inertia_kgm2,
    muPeak: muPeak * gripK, muSlide: (ti.mu_slide == null ? 0.8 : ti.mu_slide) * gripK,
    slipPeak: ti.slip_peak == null ? 0.1 : ti.slip_peak, slipFall: ti.slip_falloff == null ? 0.4 : ti.slip_falloff,
    twoStep: !!(d.launch && d.launch.two_step),
    hardcutS: ((d.launch && d.launch.hardcut_ms) || 0) / 1000,
    shiftAntilag: clamp(Number((d.launch || {}).shift_antilag || 0), 0, 1),
    fuelDump: clamp(Number((d.launch || {}).fuel_dump || 0), 0, 1),
    limiterPops: false
  };
  spec.selfShifting = spec.automatic || spec.dct;
  var cutKind = spec.diesel ? (tune.cutIgn === false ? "soft" : "hardcut") : (tune.cutIgn === false ? "fuel" : "ignition");
  spec.limiterPops = ["ignition", "hardcut"].indexOf(cutKind) >= 0 || (!spec.diesel && spec.exhaustPops >= 0.5);
  return spec;
}
function tireMu(S, slip){
  if (slip <= S.slipPeak){
    var u = slip / S.slipPeak;
    return S.muPeak * u * (2 - u);
  }
  return S.muSlide + (S.muPeak - S.muSlide) * Math.exp(-(slip - S.slipPeak) / S.slipFall);
}
function tireMuSlope(S, slip){
  if (slip <= S.slipPeak) return S.muPeak * 2 * (1 - slip / S.slipPeak) / S.slipPeak;
  return -(S.muPeak - S.muSlide) / S.slipFall * Math.exp(-(slip - S.slipPeak) / S.slipFall);
}
function torqueWot(S, rpm, boostBar){
  var t = hermite(S.tq, rpm) * (1 + boostBar * S.boostEff);
  var w = rpm * R2R;
  if (S.fuelKw > 0) t = Math.min(t, S.fuelKw * 1000 / Math.max(w, 1));
  if (S.fuelNm > 0) t = Math.min(t, S.fuelNm);
  if (S.capKw > 0) t = Math.min(t, S.capKw * 1000 / Math.max(w, 1));
  return t;
}
function boostAt(S, rpm){ return S.hasTurbo ? Math.max(hermite(S.bp, rpm), 0) : 0; }
function dynoT(S, rpm, scale){ return torqueWot(S, rpm, boostAt(S, rpm) * scale); }
function peakTorqueRpm(S, scale){
  var best = -Infinity, br = S.idle;
  for (var rpm = S.idle; rpm <= S.limiter; rpm += 50){
    var t = dynoT(S, rpm, scale);
    if (t > best){ best = t; br = rpm; }
  }
  return br;
}
function computeShiftPoints(S, boostScale){
  var n = S.ratios.length, out = [];
  if (S.selfShifting && S.autoShiftRpm > 0){
    for (var g0 = 0; g0 < n; g0++)
      out.push(g0 < n - 1 ? Math.min(S.autoShiftRpm, S.limiter - 100) : S.limiter - 150);
  } else {
    var margin = 150, tqRpm = peakTorqueRpm(S, boostScale);
    for (var g = 0; g < n; g++){
      var best = S.limiter - margin;
      if (g < n - 1){
        var stepRatio = S.ratios[g + 1] / S.ratios[g], rpm = tqRpm;
        while (rpm < S.limiter - margin){
          var here = dynoT(S, rpm, boostScale) * S.ratios[g];
          var nx = dynoT(S, rpm * stepRatio, boostScale) * S.ratios[g + 1];
          if (nx >= here){ best = rpm; break; }
          rpm += 25;
        }
      }
      out.push(best);
    }
  }
  if (S.selfShifting){
    var lim = Math.min(S.autoShiftRpms.length, Math.max(n - 1, 0));
    for (var g2 = 0; g2 < lim; g2++) out[g2] = Math.min(S.autoShiftRpms[g2], S.limiter - 100);
  }
  return out;
}
function lineBoost(S){
  var lineBar = S.antilagBar * (1 + FUEL_DUMP_BOOST * S.fuelDump);
  return Math.min(lineBar, boostAt(S, S.limiter) * LINE_BOOST_SHARE);
}

function run(specIn, tune){
  tune = tune || {};
  var S = prepare(specIn, tune);
  if (!S.ratios.length || S.tq.length < 2) return { ok: false, reason: "no gears/torque" };
  var boostScale = tune.boostScale == null ? 1 : tune.boostScale;
  var shiftPoints = computeShiftPoints(S, boostScale);
  var convK = 0;
  function converterK(){
    if (convK <= 0){
      var t = Math.max(torqueWot(S, S.convStall, boostAt(S, S.convStall)), 10);
      convK = S.convStall / Math.sqrt(t);
    }
    return convK;
  }
  function converterPump(omegaE, sr){
    var base = Math.pow(omegaE * RADS_TO_RPM / converterK(), 2);
    if (sr < 0.85) return base;
    if (sr <= 1.0) return base * (1.0 - sr) / 0.15;
    return -base * Math.min((sr - 1.0) / 0.15, 1.0);
  }
  function converterRatio(sr){ return lerp(S.convRatio, 1.0, clamp(sr, 0, 1)); }

  var st = {
    t: 0, x: 0, v: 0, omegaE: S.idle * R2R, omegaW: 0, gear: 1,
    boost: 0, throttle: 0, clutchPedal: 1, launched: false, launchPhase: false,
    launchShifts: 0, shiftCount: 0, shiftTimer: 0, engageTimer: 0, shiftLen: 0,
    fromRatio: 0, clutchLocked: false, clutchTorque: 0, limiterCut: false,
    limiterT: 0, accelFilt: 0, slip: 0, footOff: false, footT: 0,
    wheelieDeg: 0, wheelieFoot: 1, launchedAt: null
  };
  function overallRatio(){
    var r = S.ratios[st.gear - 1] * S.finalDrive;
    if (S.automatic && st.shiftTimer > 0 && st.fromRatio > 0){
      var prog = 1 - st.shiftTimer / Math.max(st.shiftLen, 0.001);
      r = lerp(st.fromRatio, r, smoothstep(0.15, 1, prog));
    }
    return r;
  }
  function rpmNow(){ return st.omegaE * RADS_TO_RPM; }
  function requestShift(to){
    if (to < 1 || to > S.ratios.length || to === st.gear || st.shiftTimer > 0) return false;
    st.fromRatio = overallRatio();
    st.gear = to;
    st.shiftLen = S.shiftTime;
    st.shiftTimer = st.shiftLen;
    st.engageTimer = 0;
    st.clutchLocked = false;
    st.shiftCount++;
    return true;
  }
  function clampEngine(){ st.omegaE = clamp(st.omegaE, 0, S.limiter * 1.35 * R2R); }
  function drivenLoad(){
    var weight = S.mass * GRAV;
    var transfer = S.mass * st.accelFilt * S.cg / Math.max(S.wheelbase, 0.1);
    var downforce = 0.5 * AIR_DENSITY * S.downforceCla * st.v * st.v;
    var frontStatic = weight * (1 - S.weightRear);
    if (S.drive === "FWD") return clamp(frontStatic - transfer + downforce * 0.4, weight * 0.05, weight);
    if (S.drive === "AWD"){
      if (S.awdShare > 0){
        var front = frontStatic - transfer + downforce * 0.4;
        var rear = weight * S.weightRear + transfer + downforce * 0.6;
        return clamp(front + rear * S.awdShare, weight * 0.05, (weight + downforce) * AWD_LOAD_FACTOR);
      }
      return (weight + downforce) * AWD_LOAD_FACTOR;
    }
    return clamp(weight * S.weightRear + transfer + downforce * 0.6, weight * 0.05, weight + downforce);
  }
  function solveDriveline(dt, fTire, k){
    var r = S.radius, ratio = overallRatio(), eta = S.eta, iE = S.inertiaE, iW = S.inertiaW;
    var engTq = st.engineTorque;
    if (st.clutchLocked){
      var iEq = iW + iE * ratio * ratio * eta;
      var tDrive = engTq * ratio * eta;
      var nw = st.omegaW + dt * (tDrive - r * fTire) / (iEq + dt * r * k);
      var alpha = (nw - st.omegaW) / dt;
      var tc = engTq - iE * ratio * alpha;
      if (Math.abs(tc) <= st.clutchCapacity){
        st.omegaW = Math.max(nw, 0);
        st.omegaE = st.omegaW * ratio;
        st.clutchTorque = tc;
        clampEngine();
        return;
      }
      st.clutchLocked = false;
    }
    var dw = st.omegaE - st.omegaW * ratio;
    var tc2 = st.clutchCapacity * Math.sign(dw);
    var ne = st.omegaE + dt * (engTq - tc2) / iE;
    var nw2 = st.omegaW + dt * (tc2 * ratio * eta - r * fTire) / (iW + dt * r * k);
    nw2 = Math.max(nw2, 0);
    var ndw = ne - nw2 * ratio;
    if (st.clutchCapacity > 0 && (Math.sign(ndw) !== Math.sign(dw) || dw === 0)){
      var iEq2 = iW + iE * ratio * ratio * eta;
      st.omegaW = Math.max((iW * nw2 + iE * ratio * eta * ne) / iEq2, 0);
      st.omegaE = st.omegaW * ratio;
      st.clutchLocked = true;
    } else {
      st.omegaE = ne;
      st.omegaW = nw2;
    }
    st.clutchTorque = tc2;
    clampEngine();
  }
  function solveConverter(dt, fTire, k){
    var r = S.radius, ratio = overallRatio(), eta = S.eta, iE = S.inertiaE, iW = S.inertiaW;
    var lockupOk = st.launched && st.gear >= S.lockupGear && st.shiftTimer <= 0 && rpmNow() > S.idle * LOCKUP_OPEN_IDLE;
    if (st.clutchLocked && lockupOk){
      st.clutchCapacity = S.clutchMax;
      solveDriveline(dt, fTire, k);
      return;
    }
    st.clutchLocked = false;
    var held = !st.launched;
    var wT = held ? 0 : st.omegaW * ratio;
    var sr = wT / Math.max(st.omegaE, 1);
    var tPump = converterPump(st.omegaE, sr);
    var tTurb = tPump * converterRatio(sr);
    st.omegaE = st.omegaE + dt * (st.engineTorque - tPump) / iE;
    if (!held && sr > 1 && st.omegaE > wT) st.omegaE = wT;
    else if (!held && sr < 1 && st.omegaE < wT) st.omegaE = wT;
    if (held){
      st.omegaW = 0;
    } else {
      st.omegaW = Math.max(st.omegaW + dt * (tTurb * ratio * eta - r * fTire) / (iW + dt * r * k), 0);
      var wT2 = st.omegaW * ratio;
      if ((sr <= 1 && wT2 > st.omegaE) || (sr > 1 && wT2 < st.omegaE)) st.omegaW = st.omegaE / ratio;
      if (lockupOk && sr >= LOCKUP_SPEED_RATIO){
        var iEq = iW + iE * ratio * ratio * eta;
        st.omegaW = Math.max((iW * st.omegaW + iE * ratio * eta * st.omegaE) / iEq, 0);
        st.omegaE = st.omegaW * ratio;
        st.clutchLocked = true;
      }
    }
    st.clutchTorque = tTurb;
    clampEngine();
  }
  function updateBoost(dt, rpm, shifting, throttleEff, throttle, launchHold, onTwoStep){
    if (!S.hasTurbo){ st.boost = 0; return; }
    var share = (st.gear >= 1 && st.gear <= S.boostGears.length) ? S.boostGears[st.gear - 1] : 1.0;
    var target = boostAt(S, rpm) * boostScale * throttleEff * share;
    if (launchHold && !S.twoStep && !S.selfShifting) target *= throttleEff;
    if (launchHold && !st.launched && S.dct){
      target = Math.max(target, boostAt(S, tune.launchRpm) * boostScale * throttle * 0.6 * share);
    } else if (onTwoStep && throttle > 0.5){
      target = Math.max(target, lineBoost(S) * boostScale);
    } else if (shifting && S.twoStep){
      target = boostAt(S, rpm) * boostScale * throttle * lerp(0.65, 0.95, S.shiftAntilag) * share;
    }
    var tau = target > st.boost ? S.spool : S.spool * 0.5;
    st.boost += (target - st.boost) * (1 - Math.exp(-dt / Math.max(tau, 0.01)));
  }
  function step(dt, throttleIn, clutchIn){
    st.t += dt;
    var rpm = rpmNow();
    st.throttle += clamp(throttleIn, 0, 1) - st.throttle > PEDAL_RATE * dt ? PEDAL_RATE * dt
      : (clamp(throttleIn, 0, 1) - st.throttle < -PEDAL_RATE * dt ? -PEDAL_RATE * dt : clamp(throttleIn, 0, 1) - st.throttle);
    if (clutchIn >= st.clutchPedal) st.clutchPedal = clutchIn;
    else st.clutchPedal = Math.max(clutchIn, st.clutchPedal - dt / Math.max(tune.launchClutchS || S.launchClutchS, 0.01));
    if (!st.launched && clutchIn < 0.5){
      st.launched = true;
      st.launchPhase = !S.automatic;
      st.launchShifts = st.shiftCount;
      st.launchedAt = st.t;
    }
    if (st.launchPhase){
      var roadRpm = st.v / S.radius * overallRatio() * RADS_TO_RPM;
      var hooked = st.clutchLocked && Math.abs(st.slip) < S.slipPeak * 1.5;
      if (roadRpm >= tune.launchRpm * 0.9 || hooked || st.shiftCount > st.launchShifts || clutchIn >= 0.5) st.launchPhase = false;
    }
    // Shifts (ideal driver at game shift points).
    var shiftingNow = st.shiftTimer > 0;
    if (S.selfShifting){
      var upRpm = Math.min(shiftPoints[st.gear - 1] == null ? S.limiter - 150 : shiftPoints[st.gear - 1], S.limiter - 150);
      if (st.launched && !shiftingNow && st.gear < S.ratios.length && st.throttle > 0.3 &&
          (rpm >= upRpm || rpm >= S.limiter - 120)) requestShift(st.gear + 1);
    } else {
      if (!shiftingNow && st.gear < S.ratios.length && rpm >= (shiftPoints[st.gear - 1] == null ? S.limiter - 150 : shiftPoints[st.gear - 1]))
        requestShift(st.gear + 1);
    }
    var shiftPedal = 0;
    if (st.shiftTimer > 0){
      st.shiftTimer -= dt;
      shiftPedal = S.selfShifting ? 0 : 1;
      if (st.shiftTimer <= 0){ st.shiftTimer = 0; st.engageTimer = S.selfShifting ? 0 : S.clutchEngage; }
    } else if (st.engageTimer > 0){
      st.engageTimer = Math.max(st.engageTimer - dt, 0);
      shiftPedal = S.clutchEngage > 0 ? st.engageTimer / S.clutchEngage : 0;
    }
    var shifting = st.shiftTimer > 0;
    var launchHold = !st.launched || st.launchPhase;
    var onTwoStep = launchHold && S.twoStep;
    var limitRpm = launchHold ? tune.launchRpm : S.limiter;
    var foot = 1;
    st.limiterT += dt;
    if (launchHold && !S.twoStep){
      var drops = 0.5;
      if (st.launched || S.automatic || drops <= 0){
        foot = clamp((limitRpm - rpm) / FOOT_HOLD_RPM, 0, 1);
      } else {
        st.footT += dt;
        if (st.footOff){
          if (rpm < limitRpm - lerp(LIMITER_HYSTERESIS_RPM, LAUNCH_BOUNCE_RPM, drops) ||
              (st.footT >= lerp(LIMITER_MAX_CUT_S, 0.2, drops) && rpm < limitRpm)){ st.footOff = false; st.footT = 0; }
        } else if (rpm >= limitRpm){ st.footOff = true; st.footT = 0; }
        foot = st.footOff ? 0 : 1;
      }
    } else if (st.limiterCut){
      var hardcut = onTwoStep && !st.launched && S.hardcutS > 0;
      var maxCut = LIMITER_MAX_CUT_S, hyst = LIMITER_HYSTERESIS_RPM;
      if (hardcut){
        maxCut = S.hardcutS;
        hyst = lerp(HARDCUT_DROP[0], HARDCUT_DROP[1], clamp((S.hardcutS * 1000 - 40) / 110, 0, 1));
      } else if (onTwoStep && !st.launched){
        maxCut = lerp(LIMITER_MAX_CUT_S, 0.2, 0.5);
        hyst = lerp(LIMITER_HYSTERESIS_RPM, LAUNCH_BOUNCE_RPM, 0.5);
      } else if (!launchHold){
        maxCut = lerp(LIMITER_MAX_CUT_S, LIMITER_HARD_CUT_S, S.limiterHard);
        hyst = lerp(LIMITER_HYSTERESIS_RPM, LIMITER_HARD_HYST_RPM, S.limiterHard);
        if (!S.diesel){
          var kk = S.limiterPops ? IGNITION_CUT_K : FUEL_CUT_K;
          maxCut *= kk; hyst *= kk;
        }
      }
      if (rpm < limitRpm - hyst || (st.limiterT >= maxCut && rpm < limitRpm + LIMITER_OVERSHOOT_RPM)){
        st.limiterCut = false; st.limiterT = 0;
      }
    } else if (rpm >= limitRpm && (st.limiterT >= LIMITER_MIN_FIRE_S || rpm >= limitRpm + LIMITER_OVERSHOOT_RPM)){
      st.limiterCut = true; st.limiterT = 0;
    }
    var throttleEff;
    if (st.limiterCut) throttleEff = 0;
    else if (shifting) throttleEff = st.throttle * foot * (S.automatic ? AUTO_SHIFT_TORQUE : (S.dct ? DCT_SHIFT_TORQUE : 0));
    else throttleEff = st.throttle * foot;
    throttleEff *= st.wheelieFoot;
    updateBoost(dt, rpm, shifting, throttleEff, st.throttle, launchHold, onTwoStep);
    var tFric = S.frictionBase + S.frictionPerK * rpm / 1000;
    var tFull = torqueWot(S, rpm, st.boost);
    if (S.gearPower.length && st.gear >= 1 && st.gear <= S.gearPower.length) tFull *= S.gearPower[st.gear - 1];
    st.engineTorque = throttleEff * (tFull + tFric) - tFric;
    if (S.selfShifting) st.engineTorque = Math.min(st.engineTorque, S.clutchMax);
    var pedal = Math.max(st.clutchPedal, shiftPedal);
    var engagement = 1 - pedal;
    st.clutchCapacity = S.clutchMax * engagement;
    if (st.launchPhase)
      st.clutchCapacity = Math.min(st.clutchCapacity, torqueWot(S, tune.launchRpm, st.boost) * S.launchSlip * st.throttle);
    st.clutchCapacity *= clamp((rpm - S.idle * 0.7) / 300, 0, 1);
    var r = S.radius;
    var normalLoad = drivenLoad();
    var denom = Math.max(Math.abs(st.v), SLIP_REF_SPEED);
    st.slip = (st.omegaW * r - st.v) / denom;
    var sAbs = Math.abs(st.slip);
    var muUsed = tireMu(S, sAbs);
    var fTire = Math.sign(st.slip) * muUsed * normalLoad;
    var k = Math.max(tireMuSlope(S, sAbs), 0) * normalLoad * r / denom;
    var oldW = st.omegaW;
    if (S.automatic) solveConverter(dt, fTire, k);
    else solveDriveline(dt, fTire, k);
    var tractionForce = fTire + k * (st.omegaW - oldW);
    var dragForce = 0.5 * AIR_DENSITY * S.dragCd * S.frontal * st.v * st.v;
    var rollForce = st.v > 0.01 ? S.rolling * S.mass * GRAV : 0;
    var nv = st.v + dt * (tractionForce - dragForce - rollForce) / S.mass;
    if (nv < 0) nv = 0;
    var accel = (nv - st.v) / dt;
    st.v = nv;
    st.x += st.v * dt;
    st.accelFilt += (accel - st.accelFilt) * (1 - Math.exp(-dt / Math.max(S.transferTau, 0.001)));
    // Wheelie (RWD): throttle foot reduction when lifted too far.
    var excess = st.accelFilt / GRAV - S.wheelieG;
    if (excess > 0 && S.drive === "RWD") st.wheelieDeg += WHEELIE_RATE * excess * dt;
    else st.wheelieDeg = Math.max(st.wheelieDeg - WHEELIE_FALL * dt, 0);
    if (S.wheelieBars){ st.wheelieDeg = 0; st.wheelieFoot = 1; }
    else if (st.wheelieDeg > WHEELIE_LIFT_DEG) st.wheelieFoot = Math.max(st.wheelieFoot - dt / 0.12, 0.35);
    else st.wheelieFoot = Math.min(st.wheelieFoot + dt / 0.25, 1);
  }

  // Pre-launch: hold at launch rpm for 1 s (two-step builds line boost;
  // converter cars stall against the held converter).
  tune.launchRpm = clamp(Number(tune.launchRpm || 3500), S.idle + 100, S.limiter - 50);
  var preSteps = Math.round(1.0 / DT);
  for (var i = 0; i < preSteps; i++) step(DT, 1, 1);
  st.launchedAt = null;
  var et = null, trapKmh = null, t100 = null;
  var prevX = st.x, prevV = st.v, prevT = st.t;
  var maxSteps = Math.round(90 / DT);
  for (var s2 = 0; s2 < maxSteps; s2++){
    step(DT, 1, 0);
    if (t100 == null && st.v >= 100 / 3.6 && st.launchedAt != null) t100 = st.t - st.launchedAt;
    if (st.x >= QUARTER_M){
      var frac = (QUARTER_M - prevX) / Math.max(st.x - prevX, 1e-9);
      var tCross = prevT + DT * frac;
      et = tCross - (st.launchedAt || 0);
      trapKmh = (prevV + (st.v - prevV) * frac) * 3.6;
      break;
    }
    prevX = st.x; prevV = st.v; prevT = st.t;
  }
  if (et == null) return { ok: false, reason: "did not reach quarter mile" };
  return { ok: true, et: et, trapKmh: trapKmh, zero100: t100 };
}
function optimize(specIn, baseTune, dims, opts){
  opts = opts || {};
  var passes = opts.passes || 2;
  var evals = 0;
  function evalET(tune){
    evals++;
    try{
      var res = run(specIn, tune);
      return (res && res.ok && isFinite(res.et)) ? res.et : Infinity;
    }catch(e){ return Infinity; }
  }
  var bestTune = clone(baseTune);
  var bestET = evalET(bestTune);
  if (!isFinite(bestET)) return { tune: bestTune, et: bestET, evals: evals };
  for (var p = 0; p < passes; p++){
    var improved = false;
    (dims || []).forEach(function(dim){
      (dim.values || []).forEach(function(v){
        var cand = clone(bestTune);
        try{ dim.set(cand, v); }catch(e){ return; }
        var et = evalET(cand);
        if (et < bestET - 0.005){ bestET = et; bestTune = cand; improved = true; }
      });
    });
    if (!improved) break;
  }
  return { tune: bestTune, et: bestET, evals: evals };
}
return { run: run, prepare: prepare, optimize: optimize };
});
