(() => {
  const $ = (id) => document.getElementById(id);
  const LAMPS = [
    "all_auto", "env", "cad_frame", "java_autoshoot", "java_pinpoint", "java_dual",
  ];
  const SEATS = [
    ["off", "关闭"], ["red_a", "红 A"], ["blue_c", "蓝 C"], ["red_ab", "红 A+B"],
  ];

  let ws = null;
  let presets = [];
  let labels = {};
  let lastTele = {};
  let dragging = false;
  let lastXY = [0, 0];
  const keys = new Set();
  let shootEdge = false;
  let outtakeEdge = false;

  function send(obj) {
    if (ws && ws.readyState === 1) ws.send(JSON.stringify(obj));
  }

  function spark(id, data, color) {
    const c = $(id);
    if (!c) return;
    const dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth || 120;
    const h = 56;
    c.width = w * dpr;
    c.height = h * dpr;
    const g = c.getContext("2d");
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    if (!data || data.length < 2) return;
    const lo = Math.min(...data);
    const hi = Math.max(...data);
    const span = (hi - lo) || 1;
    g.beginPath();
    data.forEach((v, i) => {
      const x = 2 + i * (w - 4) / (data.length - 1);
      const y = h - 4 - ((v - lo) / span) * (h - 8);
      if (i === 0) g.moveTo(x, y);
      else g.lineTo(x, y);
    });
    g.strokeStyle = color;
    g.lineWidth = 1.6;
    g.stroke();
  }

  function connect() {
    const proto = location.protocol === "https:" ? "wss" : "ws";
    ws = new WebSocket(`${proto}://${location.host}/ws`);
    ws.onopen = () => {
      $("conn").textContent = "已连接";
      $("conn").className = "conn ok";
      attachStream();
    };
    ws.onclose = () => {
      $("conn").textContent = "断开 · 重连";
      $("conn").className = "conn bad";
      setTimeout(connect, 800);
    };
    ws.onmessage = (ev) => {
      let msg;
      try { msg = JSON.parse(ev.data); } catch { return; }
      if (msg.type === "hello") {
        presets = msg.presets || [];
        labels = msg.labels || {};
        renderCams();
        return;
      }
      if (msg.type === "tele" || msg.phase) applyTele(msg);
    };
  }

  function renderCams() {
    const box = $("cams");
    box.innerHTML = "";
    presets.forEach((name) => {
      const b = document.createElement("button");
      b.type = "button";
      b.textContent = labels[name] || name;
      b.dataset.cam = name;
      b.onclick = () => send({ type: "camera", value: name });
      box.appendChild(b);
    });
  }

  function renderSeats() {
    const box = $("seats");
    box.innerHTML = "";
    SEATS.forEach(([val, lab]) => {
      const b = document.createElement("button");
      b.type = "button";
      b.textContent = lab;
      b.dataset.seat = val;
      b.onclick = () => send({ type: "seat", value: val });
      box.appendChild(b);
    });
  }

  function renderLamps() {
    const row = $("lamps");
    LAMPS.forEach((k) => {
      const s = document.createElement("span");
      s.className = "lamp";
      s.id = `lamp_${k}`;
      s.textContent = k;
      row.appendChild(s);
    });
  }

  function applyTele(t) {
    lastTele = t;
    const phase = t.phase || "—";
    const chip = $("phaseChip");
    chip.textContent = phase;
    chip.className = `phase-chip ${phase}`;
    $("clockPill").textContent =
      `t=${Number(t.t || 0).toFixed(1)} · rem=${Number(t.remaining || 0).toFixed(0)}`;
    $("seedPill").textContent = `seed ${t.seed ?? 0}`;
    if (document.activeElement !== $("seedInput")) {
      $("seedInput").value = String(t.seed ?? 0);
    }
    $("speedPill").textContent = `×${t.speed ?? 1}`;
    $("hudPhase").textContent =
      `${phase}  ·  t=${Number(t.t || 0).toFixed(1)}s  rem=${Number(t.remaining || 0).toFixed(0)}`;
    const sc = t.score || {};
    $("hudRed").textContent = sc.red ?? 0;
    $("hudBlue").textContent = sc.blue ?? 0;
    $("scoreR").textContent = sc.red ?? 0;
    $("scoreB").textContent = sc.blue ?? 0;
    $("hudMeta").textContent =
      `seed=${t.seed}  ×${t.speed}  seat=${t.seat}  cam=${t.camera}  ` +
      `${t.aim_map ? "AIM" : "—"}  ${t.paused ? "PAUSE" : "RUN"}`;
    const tip = t.tip_pct || {};
    const ht = t.hive_tips || {};
    $("tipRLab").textContent = `红 TIP载荷 ${Number(tip.red || 0).toFixed(0)}%  ·  tips=${ht.red ?? 0}`;
    $("tipBLab").textContent = `蓝 TIP载荷 ${Number(tip.blue || 0).toFixed(0)}%  ·  tips=${ht.blue ?? 0}`;
    $("tipRBar").style.width = `${Math.min(100, Number(tip.red || 0))}%`;
    $("tipBBar").style.width = `${Math.min(100, Number(tip.blue || 0))}%`;

    const robots = t.robots || {};
    $("robots").innerHTML = ["A", "B", "C", "D"].map((k) => {
      const r = robots[k] || {};
      const side = (k === "A" || k === "B") ? "red" : "blue";
      if (!r.alive) return `<div class="robot ${side}"><b>${k}</b>—</div>`;
      return `<div class="robot ${side}"><b>${k}</b>` +
        `(${Number(r.x).toFixed(2)}, ${Number(r.y).toFixed(2)}) ` +
        `θ${Number(r.yaw_deg).toFixed(0)}°  v=${Number(r.speed).toFixed(2)}  n=${r.carried}</div>`;
    }).join("");

    const prim = t.primary || {};
    $("fly").textContent =
      `飞轮 ω=${Number(prim.fly_omega || 0).toFixed(0)}  rpm≈${Number(prim.fly_rpm || 0).toFixed(0)}  shots=${prim.shots || 0}`;
    $("aim").textContent =
      `对准 ${Number(prim.aim_err_deg || 0).toFixed(1)}°  ok=${Number(prim.turret_ok || 0).toFixed(0)}`;

    const evs = (t.events || []).slice().reverse();
    $("events").innerHTML = evs.map((e) =>
      `<div>${Number(e.t).toFixed(1)} ${(e.alliance || "?")[0]} ${e.kind || ""} +${e.points || 0}</div>`
    ).join("");

    const hist = t.history || {};
    spark("cDiff", hist.score_diff || [], "#4ec4d9");
    spark("cTip", hist.tip_red || [], "#f0c14b");
    spark("cSpd", hist.speed_a || [], "#3dcf8e");

    document.querySelectorAll("#cams button").forEach((b) => {
      b.classList.toggle("active", b.dataset.cam === t.camera);
    });
    document.querySelectorAll("#seats button").forEach((b) => {
      b.classList.toggle("active", b.dataset.seat === t.seat);
    });
    $("btnAim").classList.toggle("active", !!t.aim_map);
    $("btnPause").textContent = t.paused ? "继续" : "暂停";
    $("btnPause").classList.toggle("active", !!t.paused);

    const acc = t.accept || {};
    LAMPS.forEach((k) => {
      const el = $(`lamp_${k}`);
      if (!el) return;
      const st = (acc[k] || {}).state || "";
      el.className = `lamp ${st}`;
      el.textContent = st ? `${k} ${st === "PASS" ? "✓" : st === "FAIL" ? "✗" : "…"}` : k;
    });
    const java = t.java || {};
    if (java.state && java.state !== "idle") {
      $("javaDetail").textContent = `${java.which || "?"} ${java.state}\n${(java.detail || "").slice(0, 220)}`;
    }
    const key = $("acceptKey").value;
    for (const k of ["all_auto", key]) {
      if (acc[k] && acc[k].detail) {
        $("acceptDetail").textContent = `[${k}] ${acc[k].state}\n${acc[k].detail}`;
        break;
      }
    }
  }

  function axisFromKeys(map) {
    let vx = 0, vy = 0, wz = 0;
    if (keys.has(map.fwd)) vx += 1;
    if (keys.has(map.back)) vx -= 1;
    if (keys.has(map.left)) vy += 1;
    if (keys.has(map.right)) vy -= 1;
    if (keys.has(map.ccw)) wz += 1;
    if (keys.has(map.cw)) wz -= 1;
    return { vx, vy, wz };
  }

  function pumpDrive() {
    const seat = lastTele.seat || "off";
    if (seat === "off" || lastTele.phase !== "TELEOP") {
      requestAnimationFrame(pumpDrive);
      return;
    }
    const pri = axisFromKeys({
      fwd: "w", back: "s", left: "a", right: "d", ccw: "q", cw: "e",
    });
    const msg = {
      type: "manual_drive",
      key: seat === "blue_c" ? "C" : "A",
      vx: pri.vx, vy: pri.vy, wz: pri.wz,
      intake: keys.has("shift"),
      shoot: shootEdge,
      outtake: outtakeEdge,
    };
    shootEdge = false;
    outtakeEdge = false;
    send(msg);
    if (seat === "red_ab") {
      const sec = axisFromKeys({
        fwd: "i", back: "k", left: "j", right: "l", ccw: "u", cw: "o",
      });
      send({ type: "manual_drive", key: "B", vx: sec.vx, vy: sec.vy, wz: sec.wz });
    }
    requestAnimationFrame(pumpDrive);
  }

  let blobUrl = null;
  let pulling = false;
  function attachStream() {
    if (pulling) return;
    pulling = true;
    const img = $("view");
    const tick = async () => {
      try {
        const r = await fetch(`/frame.jpg?t=${Date.now()}`, { cache: "no-store" });
        if (r.ok) {
          const blob = await r.blob();
          if (blob.size > 200) {
            const url = URL.createObjectURL(blob);
            img.src = url;
            if (blobUrl) URL.revokeObjectURL(blobUrl);
            blobUrl = url;
          }
        }
      } catch (_) { /* 下一拍再试 */ }
      setTimeout(tick, 50);
    };
    tick();
  }

  function bind() {
    renderSeats();
    renderLamps();
    $("btnPause").onclick = () => send({ type: "toggle_pause" });
    $("btnRestart").onclick = () => send({
      type: "restart", seed: Number($("seedInput").value || 0),
    });
    $("speed").oninput = (e) => send({ type: "speed", value: Number(e.target.value) });
    $("btnAim").onclick = () => send({ type: "toggle_aim_map" });
    $("btnJava").onclick = () => send({ type: "run_java", which: $("javaWhich").value });
    $("btnAccept").onclick = () => send({ type: "run_accept", key: $("acceptKey").value });

    const hit = $("hit");
    hit.addEventListener("mousedown", (e) => {
      dragging = true;
      hit.classList.add("dragging");
      lastXY = [e.clientX, e.clientY];
    });
    window.addEventListener("mouseup", () => {
      dragging = false;
      hit.classList.remove("dragging");
    });
    window.addEventListener("mousemove", (e) => {
      if (!dragging) return;
      send({ type: "orbit", dx: e.clientX - lastXY[0], dy: e.clientY - lastXY[1] });
      lastXY = [e.clientX, e.clientY];
    });
    hit.addEventListener("wheel", (e) => {
      e.preventDefault();
      send({ type: "zoom", factor: e.deltaY < 0 ? 0.9 : 1.1 });
    }, { passive: false });

    window.addEventListener("keydown", (e) => {
      const tag = (e.target && e.target.tagName) || "";
      if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
      const k = e.key.length === 1 ? e.key.toLowerCase() : e.key.toLowerCase();
      if (k === "p" || k === "escape") {
        send({ type: "toggle_pause" });
        e.preventDefault();
        return;
      }
      if (k === "g") {
        send({ type: "toggle_aim_map" });
        e.preventDefault();
        return;
      }
      if (k >= "1" && k <= "8") {
        const idx = Number(k) - 1;
        if (presets[idx]) send({ type: "camera", value: presets[idx] });
        return;
      }
      if (k === " " || k === "x") {
        shootEdge = true;
        e.preventDefault();
      }
      if (k === "control") outtakeEdge = true;
      keys.add(k === " " ? "space" : k);
    });
    window.addEventListener("keyup", (e) => {
      const k = e.key.length === 1 ? e.key.toLowerCase() : e.key.toLowerCase();
      keys.delete(k === " " ? "space" : k);
    });
    window.addEventListener("blur", () => keys.clear());
  }

  bind();
  connect();
  pumpDrive();
})();
