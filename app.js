const canvas = document.querySelector("#orbitCanvas");
const ctx = canvas.getContext("2d");

const dtInput = document.querySelector("#dt");
const radiusInput = document.querySelector("#radius");
const speedInput = document.querySelector("#speed");
const dtValue = document.querySelector("#dtValue");
const radiusValue = document.querySelector("#radiusValue");
const speedValue = document.querySelector("#speedValue");
const periodReadout = document.querySelector("#periodReadout");
const areaReadout = document.querySelector("#areaReadout");
const energyReadout = document.querySelector("#energyReadout");
const distanceMetric = document.querySelector("#distanceMetric");
const velocityMetric = document.querySelector("#velocityMetric");
const areaMetric = document.querySelector("#areaMetric");
const stabilityMetric = document.querySelector("#stabilityMetric");
const resetButton = document.querySelector("#resetButton");
const pauseButton = document.querySelector("#pauseButton");
const eulerButton = document.querySelector("#eulerButton");
const symplecticButton = document.querySelector("#symplecticButton");
const rk4Button = document.querySelector("#rk4Button");

const MU = 4 * Math.PI * Math.PI;
const TAU = Math.PI * 2;
const MAX_TRAIL = 2600;
const AREA_SAMPLE_TIME = 0.08;

const state = {
  dt: Number(dtInput.value),
  initialRadius: Number(radiusInput.value),
  speedFactor: Number(speedInput.value),
  method: "euler",
  paused: false,
  lastFrame: performance.now(),
  accumulator: 0,
  simTime: 0,
  revolutionAngle: 0,
  previousAngle: 0,
  body: null,
  initialEnergy: 0,
  trail: [],
  sectors: [],
  sectorStart: null,
  areaBucket: 0,
  areaTimer: 0,
  areaRates: [],
  energyHistory: [],
};

function clamp(value, min, max) {
  return Math.max(min, Math.min(max, value));
}

function vectorLength(x, y) {
  return Math.hypot(x, y);
}

function acceleration(x, y) {
  const rSq = x * x + y * y;
  const r = Math.sqrt(rSq);
  const factor = -MU / (rSq * r);

  return {
    ax: factor * x,
    ay: factor * y,
  };
}

function energy(body) {
  const speedSq = body.vx * body.vx + body.vy * body.vy;
  const r = vectorLength(body.x, body.y);
  return 0.5 * speedSq - MU / r;
}

function resetSimulation() {
  const r = state.initialRadius;
  const circularSpeed = Math.sqrt(MU / r);
  const v = circularSpeed * state.speedFactor;

  state.body = {
    x: r,
    y: 0,
    vx: 0,
    vy: v,
  };

  state.simTime = 0;
  state.revolutionAngle = 0;
  state.previousAngle = 0;
  state.initialEnergy = energy(state.body);
  state.trail = [{ x: state.body.x, y: state.body.y }];
  state.sectors = [];
  state.sectorStart = { x: state.body.x, y: state.body.y };
  state.areaBucket = 0;
  state.areaTimer = 0;
  state.areaRates = [];
  state.energyHistory = [];
}

function eulerStep(body, dt) {
  const a = acceleration(body.x, body.y);

  body.x += body.vx * dt;
  body.y += body.vy * dt;
  body.vx += a.ax * dt;
  body.vy += a.ay * dt;
}

function symplecticEulerStep(body, dt) {
  // 심플렉틱(반암시적) 오일러: 속도를 먼저 갱신하고 그 속도로 위치를 갱신한다.
  // 전방 오일러와 순서만 다르지만 에너지를 장기적으로 보존한다.
  const a = acceleration(body.x, body.y);

  body.vx += a.ax * dt;
  body.vy += a.ay * dt;
  body.x += body.vx * dt;
  body.y += body.vy * dt;
}

function derivatives(body) {
  const a = acceleration(body.x, body.y);

  return {
    dx: body.vx,
    dy: body.vy,
    dvx: a.ax,
    dvy: a.ay,
  };
}

function offsetBody(body, derivative, dt) {
  return {
    x: body.x + derivative.dx * dt,
    y: body.y + derivative.dy * dt,
    vx: body.vx + derivative.dvx * dt,
    vy: body.vy + derivative.dvy * dt,
  };
}

function rk4Step(body, dt) {
  const k1 = derivatives(body);
  const k2 = derivatives(offsetBody(body, k1, dt * 0.5));
  const k3 = derivatives(offsetBody(body, k2, dt * 0.5));
  const k4 = derivatives(offsetBody(body, k3, dt));

  body.x += (dt / 6) * (k1.dx + 2 * k2.dx + 2 * k3.dx + k4.dx);
  body.y += (dt / 6) * (k1.dy + 2 * k2.dy + 2 * k3.dy + k4.dy);
  body.vx += (dt / 6) * (k1.dvx + 2 * k2.dvx + 2 * k3.dvx + k4.dvx);
  body.vy += (dt / 6) * (k1.dvy + 2 * k2.dvy + 2 * k3.dvy + k4.dvy);
}

function integrate(dt) {
  const before = { x: state.body.x, y: state.body.y };

  if (state.method === "rk4") {
    rk4Step(state.body, dt);
  } else if (state.method === "symplectic") {
    symplecticEulerStep(state.body, dt);
  } else {
    eulerStep(state.body, dt);
  }

  const after = { x: state.body.x, y: state.body.y };
  const sweptArea = Math.abs(before.x * after.y - after.x * before.y) * 0.5;
  const angle = Math.atan2(after.y, after.x);
  let deltaAngle = angle - state.previousAngle;

  if (deltaAngle < -Math.PI) deltaAngle += TAU;
  if (deltaAngle > Math.PI) deltaAngle -= TAU;
  state.revolutionAngle += deltaAngle;
  state.previousAngle = angle;
  state.areaBucket += sweptArea;
  state.areaTimer += dt;

  if (state.areaTimer >= AREA_SAMPLE_TIME) {
    const areaRate = state.areaBucket / state.areaTimer;
    state.areaRates.push(areaRate);
    state.sectors.push({
      ax: state.sectorStart.x,
      ay: state.sectorStart.y,
      bx: after.x,
      by: after.y,
      rate: areaRate,
    });
    state.sectorStart = { x: after.x, y: after.y };
    state.areaBucket = 0;
    state.areaTimer = 0;

    if (state.areaRates.length > 46) state.areaRates.shift();
    if (state.sectors.length > 16) state.sectors.shift();
  }

  state.simTime += dt;
  state.trail.push({ x: state.body.x, y: state.body.y });
  if (state.trail.length > MAX_TRAIL) state.trail.shift();

  if (state.energyHistory.length > 320) state.energyHistory.shift();
  state.energyHistory.push(relativeEnergyError());

  const distance = vectorLength(state.body.x, state.body.y);
  if (distance > 12 || distance < 0.08 || !Number.isFinite(distance)) {
    resetSimulation();
  }
}

function relativeEnergyError() {
  return ((energy(state.body) - state.initialEnergy) / Math.abs(state.initialEnergy)) * 100;
}

function areaDeviation() {
  if (state.areaRates.length < 4) return 0;

  const avg = state.areaRates.reduce((sum, value) => sum + value, 0) / state.areaRates.length;
  const maxDeviation = state.areaRates.reduce((max, value) => {
    return Math.max(max, Math.abs(value - avg));
  }, 0);

  return avg === 0 ? 0 : (maxDeviation / avg) * 100;
}

function syncControls() {
  state.dt = Number(dtInput.value);
  state.initialRadius = Number(radiusInput.value);
  state.speedFactor = Number(speedInput.value);

  dtValue.textContent = state.dt.toFixed(3);
  radiusValue.textContent = `${state.initialRadius.toFixed(2)} AU`;
  speedValue.textContent = `${state.speedFactor.toFixed(2)} v_c`;
}

function resizeCanvas() {
  const rect = canvas.getBoundingClientRect();
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  canvas.width = Math.max(1, Math.floor(rect.width * ratio));
  canvas.height = Math.max(1, Math.floor(rect.height * ratio));
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
}

function viewport() {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  const scale = Math.min(width, height) / 4.5;

  return {
    width,
    height,
    cx: width * 0.5,
    cy: height * 0.5,
    scale,
  };
}

function toScreen(point, view) {
  return {
    x: view.cx + point.x * view.scale,
    y: view.cy - point.y * view.scale,
  };
}

function drawGrid(view) {
  ctx.clearRect(0, 0, view.width, view.height);
  ctx.save();
  ctx.strokeStyle = "rgba(125, 184, 255, 0.11)";
  ctx.lineWidth = 1;

  for (let au = 0.5; au <= 3; au += 0.5) {
    ctx.beginPath();
    ctx.arc(view.cx, view.cy, au * view.scale, 0, TAU);
    ctx.stroke();
  }

  ctx.strokeStyle = "rgba(241, 244, 239, 0.10)";
  ctx.beginPath();
  ctx.moveTo(0, view.cy);
  ctx.lineTo(view.width, view.cy);
  ctx.moveTo(view.cx, 0);
  ctx.lineTo(view.cx, view.height);
  ctx.stroke();
  ctx.restore();
}

function drawSectors(view) {
  if (state.sectors.length === 0) return;

  const rates = state.sectors.map((sector) => sector.rate);
  const avg = rates.reduce((sum, value) => sum + value, 0) / rates.length;

  state.sectors.forEach((sector, index) => {
    const a = toScreen({ x: sector.ax, y: sector.ay }, view);
    const b = toScreen({ x: sector.bx, y: sector.by }, view);
    const relative = avg > 0 ? Math.abs(sector.rate - avg) / avg : 0;
    const alpha = clamp(0.06 + index / state.sectors.length * 0.18, 0.06, 0.24);

    ctx.fillStyle = relative > 0.12 ? `rgba(255, 125, 110, ${alpha + 0.12})` : `rgba(139, 226, 162, ${alpha})`;
    ctx.beginPath();
    ctx.moveTo(view.cx, view.cy);
    ctx.lineTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.closePath();
    ctx.fill();
  });
}

function drawTrail(view) {
  if (state.trail.length < 2) return;

  ctx.save();
  ctx.lineWidth = 2;
  for (let i = 1; i < state.trail.length; i += 1) {
    const a = toScreen(state.trail[i - 1], view);
    const b = toScreen(state.trail[i], view);
    const alpha = i / state.trail.length;
    ctx.strokeStyle = `rgba(125, 184, 255, ${0.08 + alpha * 0.58})`;
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();
  }
  ctx.restore();
}

function drawEnergyChart(view) {
  const x = 20;
  const y = 20;
  const width = Math.min(260, view.width - 40);
  const height = 78;
  const values = state.energyHistory;

  ctx.save();
  ctx.fillStyle = "rgba(8, 11, 16, 0.72)";
  ctx.strokeStyle = "rgba(241, 244, 239, 0.14)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.roundRect(x, y, width, height, 6);
  ctx.fill();
  ctx.stroke();

  ctx.fillStyle = "rgba(169, 182, 189, 0.95)";
  ctx.font = "12px ui-sans-serif, system-ui";
  ctx.fillText("Energy error", x + 10, y + 18);

  ctx.strokeStyle = "rgba(241, 244, 239, 0.16)";
  ctx.beginPath();
  ctx.moveTo(x + 10, y + height / 2 + 8);
  ctx.lineTo(x + width - 10, y + height / 2 + 8);
  ctx.stroke();

  if (values.length > 1) {
    ctx.strokeStyle = Math.abs(values.at(-1)) > 8 ? "rgba(255, 125, 110, 0.9)" : "rgba(240, 201, 106, 0.9)";
    ctx.lineWidth = 2;
    ctx.beginPath();
    values.forEach((value, index) => {
      const px = x + 10 + (index / (values.length - 1)) * (width - 20);
      const py = y + height / 2 + 8 - clamp(value, -25, 25) * 1.05;
      if (index === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }
  ctx.restore();
}

function drawBodies(view) {
  const planet = toScreen(state.body, view);
  const distance = vectorLength(state.body.x, state.body.y);
  const gravity = acceleration(state.body.x, state.body.y);
  const gravityEnd = toScreen(
    {
      x: state.body.x + gravity.ax * 0.012,
      y: state.body.y + gravity.ay * 0.012,
    },
    view,
  );

  const starGlow = ctx.createRadialGradient(view.cx, view.cy, 0, view.cx, view.cy, 42);
  starGlow.addColorStop(0, "rgba(240, 201, 106, 0.92)");
  starGlow.addColorStop(0.32, "rgba(240, 201, 106, 0.38)");
  starGlow.addColorStop(1, "rgba(240, 201, 106, 0)");
  ctx.fillStyle = starGlow;
  ctx.beginPath();
  ctx.arc(view.cx, view.cy, 42, 0, TAU);
  ctx.fill();

  ctx.fillStyle = "#f0c96a";
  ctx.beginPath();
  ctx.arc(view.cx, view.cy, 9, 0, TAU);
  ctx.fill();

  ctx.strokeStyle = "rgba(255, 125, 110, 0.86)";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(planet.x, planet.y);
  ctx.lineTo(gravityEnd.x, gravityEnd.y);
  ctx.stroke();

  ctx.fillStyle = "#7db8ff";
  ctx.beginPath();
  ctx.arc(planet.x, planet.y, clamp(8 / Math.sqrt(distance), 5, 11), 0, TAU);
  ctx.fill();

  ctx.strokeStyle = "rgba(125, 184, 255, 0.42)";
  ctx.lineWidth = 8;
  ctx.beginPath();
  ctx.arc(planet.x, planet.y, clamp(8 / Math.sqrt(distance), 5, 11), 0, TAU);
  ctx.stroke();
}

function updateMetrics() {
  const distance = vectorLength(state.body.x, state.body.y);
  const speed = vectorLength(state.body.vx, state.body.vy);
  const areaDev = areaDeviation();
  const energyErr = relativeEnergyError();
  const areaRate = state.areaRates.length > 0 ? state.areaRates.at(-1) : 0;
  const revolutions = Math.abs(state.revolutionAngle / TAU);

  let stability = "안정적";
  if (Math.abs(energyErr) > 18 || distance > 3.5) stability = "발산 경향";
  if (distance < 0.35) stability = "수축 경향";
  if (state.method === "euler" && state.dt > 0.07) stability = `${stability} / dt 큼`;

  periodReadout.textContent = `공전 진행: ${revolutions.toFixed(2)} rev`;
  areaReadout.textContent = `면적 편차: ${areaDev.toFixed(2)}%`;
  energyReadout.textContent = `에너지 오차: ${energyErr.toFixed(2)}%`;
  distanceMetric.textContent = `${distance.toFixed(3)} AU`;
  velocityMetric.textContent = `${speed.toFixed(3)} AU/yr`;
  areaMetric.textContent = `${areaRate.toFixed(4)} AU^2/yr`;
  stabilityMetric.textContent = stability;
}

function draw() {
  const view = viewport();
  drawGrid(view);
  drawSectors(view);
  drawTrail(view);
  drawBodies(view);
  drawEnergyChart(view);
}

function animate(now) {
  const frameDt = Math.min((now - state.lastFrame) / 1000, 0.05);
  state.lastFrame = now;

  if (!state.paused) {
    state.accumulator += frameDt;
    const stepsPerFrame = Math.min(16, Math.max(1, Math.round(0.016 / state.dt)));
    const simStep = state.dt;

    for (let i = 0; i < stepsPerFrame; i += 1) {
      integrate(simStep);
    }
  }

  draw();
  updateMetrics();
  requestAnimationFrame(animate);
}

function setMethod(method) {
  state.method = method;
  eulerButton.classList.toggle("active", method === "euler");
  symplecticButton.classList.toggle("active", method === "symplectic");
  rk4Button.classList.toggle("active", method === "rk4");
  resetSimulation();
}

dtInput.addEventListener("input", () => {
  syncControls();
});

radiusInput.addEventListener("input", () => {
  syncControls();
  resetSimulation();
});

speedInput.addEventListener("input", () => {
  syncControls();
  resetSimulation();
});

resetButton.addEventListener("click", resetSimulation);

pauseButton.addEventListener("click", () => {
  state.paused = !state.paused;
  pauseButton.textContent = state.paused ? "계속 재생" : "일시정지";
});

eulerButton.addEventListener("click", () => setMethod("euler"));
symplecticButton.addEventListener("click", () => setMethod("symplectic"));
rk4Button.addEventListener("click", () => setMethod("rk4"));
window.addEventListener("resize", resizeCanvas);

resizeCanvas();
syncControls();
resetSimulation();
requestAnimationFrame(animate);
