// Shuttlecock rigid-body physics (6 degrees of freedom).
// World frame: x along the court (net at x = 0), y up, z across the court. SI units.
// Body frame: +Y points from the skirt to the cork nose (the shuttle's axis).
(function (root) {
  'use strict';

  // ---------- small vector / quaternion helpers ----------
  const v3 = (x = 0, y = 0, z = 0) => ({ x, y, z });
  const add = (a, b) => v3(a.x + b.x, a.y + b.y, a.z + b.z);
  const sub = (a, b) => v3(a.x - b.x, a.y - b.y, a.z - b.z);
  const scl = (a, s) => v3(a.x * s, a.y * s, a.z * s);
  const dot = (a, b) => a.x * b.x + a.y * b.y + a.z * b.z;
  const cross = (a, b) => v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
  const len = (a) => Math.sqrt(dot(a, a));
  const norm = (a) => { const l = len(a); return l > 1e-12 ? scl(a, 1 / l) : v3(0, 1, 0); };

  const q4 = (w = 1, x = 0, y = 0, z = 0) => ({ w, x, y, z });
  const qmul = (a, b) => q4(
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w);
  const qnorm = (q) => { const l = Math.hypot(q.w, q.x, q.y, q.z); return q4(q.w / l, q.x / l, q.y / l, q.z / l); };
  const qconj = (q) => q4(q.w, -q.x, -q.y, -q.z);
  const qrot = (q, v) => { const r = qmul(qmul(q, q4(0, v.x, v.y, v.z)), qconj(q)); return v3(r.x, r.y, r.z); };
  // quaternion that rotates unit vector a onto unit vector b
  const qFromTo = (a, b) => {
    const d = dot(a, b);
    if (d < -0.999999) { // opposite: rotate 180° about any perpendicular axis
      let ax = cross(v3(1, 0, 0), a); if (len(ax) < 1e-6) ax = cross(v3(0, 0, 1), a);
      ax = norm(ax); return q4(0, ax.x, ax.y, ax.z);
    }
    const c = cross(a, b);
    return qnorm(q4(1 + d, c.x, c.y, c.z));
  };
  const qAxisAngle = (ax, ang) => { const s = Math.sin(ang / 2); ax = norm(ax); return q4(Math.cos(ang / 2), ax.x * s, ax.y * s, ax.z * s); };

  // ---------- shuttle & environment ----------
  const G = 9.81;
  const SHUTTLE_TYPES = {
    feather: { mass: 0.0051, skirtDia: 0.066, It: 1.2e-6, Ia: 0.9e-6, cpOffset: 0.030, spinPerMps: 5, pitchDamp: 2.5, sideDrag: 0.45, baseDamp: 2, hitTilt: 30, label: 'Feather (goose)' },
    nylon:   { mass: 0.0053, skirtDia: 0.066, It: 1.4e-6, Ia: 1.0e-6, cpOffset: 0.027, spinPerMps: 3,  pitchDamp: 2.0, sideDrag: 0.45, baseDamp: 2, hitTilt: 30, label: 'Nylon' }
  };

  // Air density from altitude (m) and temperature (°C): ISA pressure model + ideal gas.
  function airDensity(altitude, tempC) {
    const p = 101325 * Math.pow(1 - 2.25577e-5 * altitude, 5.25588);
    return p / (287.05 * (tempC + 273.15));
  }

  function makeParams(opts = {}) {
    const type = SHUTTLE_TYPES[opts.type || 'feather'];
    const rho = airDensity(opts.altitude ?? 0, opts.temp ?? 20);
    const area = Math.PI * (type.skirtDia / 2) ** 2;
    const vtRef = opts.terminalVelocity ?? 6.7; // terminal speed at sea level, 20 °C (speed grade)
    const rhoRef = airDensity(0, 20);
    const Cd = 2 * type.mass * G / (rhoRef * area * vtRef * vtRef);
    const vt = Math.sqrt(2 * type.mass * G / (rho * area * Cd));
    return {
      ...type, rho, area, Cd, vt,
      wind: opts.wind || v3(0, 0, 0),
      flip: opts.flip ?? true
    };
  }

  // Court geometry (doubles), metres
  const COURT = { halfLen: 6.7, halfWid: 3.05, singlesHalfWid: 2.59, netH: 1.524, netBottom: 0.76, shortService: 1.98, longServiceDoubles: 5.94 };

  function createState(params, launch) {
    const dir = norm(launch.dir);
    const vel = scl(dir, launch.speed);
    // Off the racket the shuttle is skirt-first (it was flying cork-first toward the racket).
    // A small tilt from perfectly reversed seeds the flip direction, as in a real hit.
    let axis;
    if (params.flip) {
      const side = norm(cross(dir, v3(0, 1, 0)).x === 0 && cross(dir, v3(0, 1, 0)).z === 0 ? v3(0, 0, 1) : cross(dir, v3(0, 1, 0)));
      axis = norm(add(scl(dir, -1), scl(side, Math.tan((launch.tilt ?? params.hitTilt) * Math.PI / 180))));
    } else axis = dir;
    const st = {
      t: 0,
      pos: { ...launch.pos },
      vel,
      q: qFromTo(v3(0, 1, 0), axis),
      w: v3(0, 0, 0),           // angular velocity, world frame (set below)
      phase: 'flight',          // flight | rolling | rest
      events: [],
      firstBounce: null,
      apex: launch.pos.y,
      flipTime: null,
      restT: 0
    };
    // The racket also sets the shuttle turning. Cohen et al. (2015) estimate about 1 rad/s per m/s;
    // launch.pitchRate overrides it (their high-speed films measured 28 and 206 rad/s).
    if (params.flip) {
      const rate = launch.pitchRate ?? launch.speed * 1.0;
      const ax = qrot(st.q, v3(0, 1, 0));
      const rot = cross(ax, dir);
      if (len(rot) > 1e-9) st.w = scl(norm(rot), rate);
    }
    return st;
  }

  // Aerodynamic force & torque at the current state
  function aero(p, s) {
    const axis = qrot(s.q, v3(0, 1, 0));
    const rcp = scl(axis, -p.cpOffset);                // CoM -> centre of pressure (towards skirt)
    const vAir = sub(add(s.vel, cross(s.w, rcp)), p.wind); // air-relative velocity at the CP
    const sp = len(vAir);
    let F = v3(), tau = v3(), aoa = 0;
    if (sp > 1e-6) {
      const cosA = Math.max(-1, Math.min(1, dot(norm(vAir), axis)));
      aoa = Math.acos(cosA);
      const sin2 = 1 - cosA * cosA;
      const cd = p.Cd * (1 + p.sideDrag * sin2);             // more drag when flying side-on
      F = scl(vAir, -0.5 * p.rho * cd * p.area * sp);
      tau = cross(rcp, F);
    }
    // feather vanes spin the shuttle about its axis (only when flying cork-first)
    const vAxial = dot(sub(s.vel, p.wind), axis);
    const wAx = dot(s.w, axis);
    const wTarget = Math.max(0, vAxial) * p.spinPerMps;
    const tauSpin = (p.Ia * (wTarget - wAx)) * (Math.abs(vAxial) / 0.25 + 4);
    tau = add(tau, scl(axis, tauSpin));
    // small extra transverse damping from the skirt's flexing feathers
    // pitch/yaw damping grows with airspeed (feather skirt resists turning)
    const wTrans = sub(s.w, scl(axis, wAx));
    tau = add(tau, scl(wTrans, -p.It * (p.baseDamp + p.pitchDamp * sp)));
    return { F, tau, aoa, axis, speedAir: sp };
  }

  function angularAccel(p, s, tauWorld) {
    // body frame: Euler's equations with I = diag(It, Ia, It)
    const qi = qconj(s.q);
    const wb = qrot(qi, s.w);
    const tb = qrot(qi, tauWorld);
    const Iw = v3(p.It * wb.x, p.Ia * wb.y, p.It * wb.z);
    const gyro = cross(wb, Iw);
    const ab = v3((tb.x - gyro.x) / p.It, (tb.y - gyro.y) / p.Ia, (tb.z - gyro.z) / p.It);
    return qrot(s.q, ab);
  }

  function integrateOrientation(s, dt) {
    const wl = len(s.w);
    if (wl > 1e-9) s.q = qnorm(qmul(qAxisAngle(s.w, wl * dt), s.q));
  }

  const CONTACT_H = 0.014; // CoM height when the cork touches the floor

  function step(p, s, dt) {
    if (s.phase === 'rest') { s.t += dt; return; }
    const a = aero(p, s);
    const acc = add(scl(a.F, 1 / p.mass), v3(0, -G, 0));
    const prev = { ...s.pos };
    s.vel = add(s.vel, scl(acc, dt));
    s.pos = add(s.pos, scl(s.vel, dt));
    s.w = add(s.w, scl(angularAccel(p, s, a.tau), dt));
    integrateOrientation(s, dt);
    s.t += dt;
    s.aoa = a.aoa;
    if (s.pos.y > s.apex) s.apex = s.pos.y;
    if (s.flipTime === null && p.flip && a.aoa < (10 * Math.PI / 180) && s.t > 0.001) s.flipTime = s.t;

    // ---- net ----
    if ((prev.x < 0) !== (s.pos.x < 0) && s.phase === 'flight') {
      const f = prev.x / (prev.x - s.pos.x);
      const yc = prev.y + (s.pos.y - prev.y) * f;
      const zc = prev.z + (s.pos.z - prev.z) * f;
      if (Math.abs(zc) <= COURT.halfWid + 0.3) {
        if (yc <= COURT.netH && yc >= COURT.netBottom) {
          const tape = yc > COURT.netH - 0.04;
          if (tape) { // net cord: clips the tape, loses most horizontal speed
            s.vel = v3(s.vel.x * 0.3, Math.abs(s.vel.y) * 0.2 + 1.2, s.vel.z * 0.5);
            s.w = scl(s.w, 0.3);
            s.events.push({ t: s.t, type: 'netcord', pos: { ...s.pos } });
          } else {   // caught in the mesh
            s.pos.x = prev.x;
            s.vel = v3(-s.vel.x * 0.04, Math.min(s.vel.y, 0) * 0.2, s.vel.z * 0.1);
            s.w = scl(s.w, 0.1);
            s.events.push({ t: s.t, type: 'net', pos: { ...s.pos } });
          }
        }
      }
    }

    // ---- floor ----
    if (s.pos.y <= CONTACT_H) {
      s.pos.y = CONTACT_H;
      if (s.firstBounce === null) {
        s.firstBounce = { t: s.t, pos: { ...s.pos }, speed: len(s.vel) };
        s.events.push({ t: s.t, type: 'land', pos: { ...s.pos } });
      }
      if (s.vel.y < 0) {
        const vy = -s.vel.y * 0.18;
        s.vel = v3(s.vel.x * 0.35, vy < 0.15 ? 0 : vy, s.vel.z * 0.35);
        s.w = scl(s.w, 0.25);
      }
      if (len(s.vel) < 0.12) { s.phase = 'rest'; s.vel = v3(); s.w = v3(); s.restT = s.t; }
      else s.phase = 'rolling';
    } else if (s.phase === 'rolling' && s.pos.y > CONTACT_H + 0.002) {
      s.phase = 'flight';
    }
  }

  // Analytic no-drag trajectory for comparison
  function vacuumPath(launch, tMax, n = 200) {
    const out = [];
    const d = norm(launch.dir), v = scl(d, launch.speed);
    for (let i = 0; i <= n; i++) {
      const t = tMax * i / n;
      const y = launch.pos.y + v.y * t - 0.5 * G * t * t;
      out.push({ t, x: launch.pos.x + v.x * t, y, z: launch.pos.z + v.z * t });
      if (y < 0) break;
    }
    return out;
  }

  function judge(pt) {
    if (!pt) return null;
    const inX = pt.x > 0 && pt.x <= COURT.halfLen;
    const inZ = Math.abs(pt.z) <= COURT.halfWid;
    return inX && inZ ? 'IN' : 'OUT';
  }

  const api = { v3, add, sub, scl, dot, cross, len, norm, q4, qmul, qrot, qconj, qnorm, qFromTo, qAxisAngle,
    G, SHUTTLE_TYPES, COURT, airDensity, makeParams, createState, step, aero, vacuumPath, judge };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.ShuttlePhysics = api;
})(typeof window !== 'undefined' ? window : globalThis);
