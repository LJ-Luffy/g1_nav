"use strict";

const element = id => document.getElementById(id);
const mapCanvas = element("map");
const trendCanvas = element("trend");
const stationSelect = element("station");
const stationDialog = element("station-dialog");
const targetInputs = ["target-x", "target-y", "target-yaw"].map(element);
const speedRows = new Map(Array.from(document.querySelectorAll("[data-speed]"), row => [row.dataset.speed, Array.from(row.cells).slice(1)]));
const chartColors = {
  sdk: "#9b64b7", request: "#c58b32", controller: "#537bc5", approved: "#179daf", measured: "#087f78",
};
const modes = {
  hardware: ["实机运动", "warn"],
  dry_run: ["实机 · 拟运行", "info"],
  simulation: ["仿真", "info"],
};
const taskLabels = {
  pending: ["正在提交", "info"], accepted: ["等待执行", "info"], executing: ["导航中", "info"],
  canceling: ["取消中", "warn"], succeeded: ["已到达", "good"], canceled: ["已取消", "warn"],
  aborted: ["未到达", "bad"], rejected: ["目标被拒绝", "bad"],
  interrupted: ["任务中断", "warn"], unknown: ["状态待确认", "warn"],
};
const phases = {
  idle: "空闲", inactive: "空闲", waiting_map: "等待地图", waiting_transform: "等待坐标变换",
  waiting_sensors: "等待传感器", following: "沿路线导航", retrying: "正在重试",
  waiting_route: "等待可行路线", escaping: "正在脱困", arrived: "到达目标",
};
const stopReasons = {
  localization: "定位数据失效", cloud: "点云数据失效", cmd: "速度指令失效",
  marking: "障碍点云数据失效",
  controller: "控制器数据失效", odom: "里程计数据失效", invalid_controller: "控制器指令异常",
  nonfinite_command: "平滑速度数据异常", measured_velocity_invalid: "实测速度超出合理范围",
  collision: "障碍保护", obstacle: "障碍保护", near_obstacle: "障碍保护",
  collision_stopping_distance: "制动距离内有障碍", collision_release_wait: "等待障碍净空",
  obstacle_geometry_stale: "障碍数据过期", obstacle_geometry: "等待点云与里程计对齐",
  sdk_error: "实机接口返回错误", fsm_unavailable: "运控状态失效",
  fsm_changed: "G1 已离开行走运控", sdk_rearm: "速度接口尚未恢复", out_of_map: "超出地图",
  approval_timeout: "保护指令超时", control_processing_timeout: "速度处理超时",
  nav2_zero: "控制器发出零速", smoothed_zero: "平滑器发出零速", motion: "速度保护通过",
};
const chartWindow = 30000;

let snapshot = {};
let online = false;
let grid = null;
let gridError = "";
let selected = null;
let selectedName = "";
let preview = null;
let lastStations = "";
let pending = false;
let stationPending = false;
let stationDraft = null;
let panMode = false;
let followingRobot = false;
const trail = [];
let gesture = null;
let camera = null;
let mapSize = null;
let axis = 0;
const samples = [];
const layers = { path: true, stations: true, obstacles: true, trail: true };
const viewTitles = { navigation: "导航控制", diagnostics: "趋势与诊断", reports: "测试报告", guide: "使用指南" };
let currentView = "navigation";

function selectView() {
  const requested = location.hash.slice(1);
  currentView = Object.hasOwn(viewTitles, requested) ? requested : "navigation";
  for (const name of Object.keys(viewTitles)) element("view-" + name).hidden = name !== currentView;
  for (const link of document.querySelectorAll("[data-view]")) {
    if (link.dataset.view === currentView) link.setAttribute("aria-current", "page");
    else link.removeAttribute("aria-current");
  }
  showText("page-title", viewTitles[currentView]);
  if (requested !== "settings") window.scrollTo(0, 0);
  if (currentView === "reports") loadReports();
  if (currentView === "navigation" && !savedSettings) loadSettings();
  requestAnimationFrame(() => {
    if (currentView === "navigation" && grid && !camera) fitMap();
    else drawMap();
    drawTrend();
    if (requested === "settings") element("settings").scrollIntoView();
  });
}
window.addEventListener("hashchange", selectView);

const finite = Number.isFinite;
const number = (value, places = 2) => finite(value) ? value.toFixed(places) : "—";
const withUnit = (value, unit, places = 2) => finite(value) ? number(value, places) + " " + unit : "—";
const percent = (ratio, places) => finite(ratio) ? withUnit(ratio * 100, "%", places) : "—";
const degrees = value => value * 180 / Math.PI;
const radians = value => value * Math.PI / 180;
const wrapAngle = value => Math.atan2(Math.sin(value), Math.cos(value));
const validPose = pose => pose && [pose.x, pose.y, pose.yaw].every(finite);
const activeGoal = goal => ["pending", "accepted", "executing", "canceling"].includes(goal?.state);
const currentGrid = () => grid && grid.revision === snapshot.map_revision;
const showText = (id, value) => { element(id).textContent = value; };

function badge(id, text, tone = "") {
  const node = element(id);
  node.textContent = text;
  node.dataset.tone = tone;
}

async function request(url, data, timeout = 8000) {
  const options = { cache: "no-store", signal: AbortSignal.timeout(timeout) };
  if (data !== undefined) {
    options.method = "POST";
    options.headers = { "Content-Type": "application/json" };
    options.body = JSON.stringify(data);
  }
  const response = await fetch(url, options);
  const body = await response.json();
  if (!response.ok) {
    throw new Error(body.error || "请求失败（" + response.status + "）");
  }
  return body;
}

function feedback(id, message = "", bad = false) {
  const box = element(id);
  box.textContent = message;
  box.hidden = !message;
  box.dataset.tone = bad ? "bad" : "good";
}

function updateControls() {
  const goal = snapshot.goal;
  const active = online && activeGoal(goal);
  element("target-editor").hidden = active;
  element("goal-actions").hidden = active;
  element("station-actions").hidden = active;
  showText("task-title", active ? "任务操作" : "发送目标");
  showText("target-hint", selected ? (selectedName || "目标") + " · " +
    number(selected.x) + ", " + number(selected.y) + " m / " + number(degrees(selected.yaw), 1) + "°" : "尚未选择目标");
  const selecting = online && currentGrid() && snapshot.can_preview;
  element("localize").disabled = !(online && currentGrid() && selected && snapshot.can_localize && !pending);
  element("preview").disabled = !(selecting && selected && !pending);
  element("start").disabled = !(online && currentGrid() && selected && snapshot.can_start && !pending);
  const editStations = online && currentGrid() && snapshot.session?.valid && !stationPending;
  element("save-station-target").disabled = !(editStations && selected);
  element("save-station-current").disabled = !(editStations && validPose(snapshot.pose));
  element("delete-station").disabled = !(editStations && stationSelect.value);
  element("cancel").disabled = !(online && goal?.can_cancel && !pending);
  element("cancel").hidden = !active;
  element("target-hint").hidden = active || !element("target-map").hidden;
  element("center-robot").setAttribute("aria-pressed", followingRobot);
  showText("map-instruction", active ? "箭头为前方，细线为实际轨迹" : preview && finite(preview.distance) ?
    "预览路线 · " + withUnit(preview.distance, "m") : selected ? "虚线显示进站占地" : "按住地图，拖出目标朝向");
  mapCanvas.dataset.interactive = Boolean(online && currentGrid());
  mapCanvas.dataset.pan = panMode || active;
  element("pan-map").setAttribute("aria-pressed", panMode || active);
  element("select-map").setAttribute("aria-pressed", !(panMode || active));
  element("select-map").disabled = !grid || active;
  element("center-robot").disabled = !(online && currentGrid() && validPose(snapshot.pose));
  element("relative-create").disabled = !(online && currentGrid() && validPose(snapshot.pose) && snapshot.can_preview);
  updateWorkflow();
  for (const id of ["zoom-in", "zoom-out", "fit-map", "pan-map"]) element(id).disabled = !grid;
}

function updateWorkflow() {
  const data = online ? snapshot : {};
  let detail = "";
  if (!online) detail = "网页连接已断开，请检查启动网页的终端。";
  else if (!data.session?.valid) detail = data.runtime?.operation ? "正在启动，等待地图和定位就绪。" :
    (data.runtime?.simulation ? "点击右上角「启动仿真」，等待地图和定位就绪。" : "点击右上角「启动导航」，需要时在本页设置机器人初始位姿。");
  else if (!data.pose) detail = data.session.mode === "simulation" ? "等待自动定位。" : "在地图选择实际位置与朝向，展开「设置机器人位置」提交。";
  else if (activeGoal(data.goal))
    detail = data.goal.can_cancel ? "" : "外部任务；可在原入口取消，或点右上角结束本次导航。";
  else if (!data.ready) detail = "等待导航节点就绪。";

  if (pending) detail = "正在处理…";
  showText("control-hint", detail);
  element("control-hint").hidden = !detail;
}

function updateStations(stations) {
  const signature = JSON.stringify(stations);
  if (signature === lastStations) return;
  lastStations = signature;
  showText("station-count", stations.length);
  const first = stations.length ? "请选择点位" : "当前地图暂无点位";
  stationSelect.replaceChildren(new Option(first, ""), ...stations.map(item => new Option(item.name, item.name)));
  stationSelect.disabled = !stations.length;
  stationSelect.value = selectedName;
}

function updateHealth(data) {
  const loc = data.localization || {};
  const matched = loc.state === "matched" || loc.state === "ready" || (loc.healthy && validPose(data.pose));
  badge("localization", matched ? "已匹配" : loc.state === "rejected" ? "匹配已拒绝" :
    loc.state === "seeded" ? "等待初始匹配" : "等待定位", matched ? "good" : "");
  const recovery = data.recovery || {};
  showText("recovery", phases[recovery.state] || (recovery.state ? "正在处理任务" : "等待任务"));

  const command = data.command || {};
  const blocked = command.blocked || [];
  const waitingGoal = !activeGoal(data.goal) && command.state === "blocked" && blocked.length > 0 &&
    blocked.every(code => code === "cmd" || code === "controller");
  const stopped = !waitingGoal && (blocked.length > 0 || command.state === "blocked" || command.state === "sdk_error");
  badge("guard", waitingGoal ? "等待目标" : stopped ? "已限制运动" : command.state === "commanding_motion" ? "允许输出" :
    command.state === "nav2_zero_command" ? "零速指令" : "等待指令", stopped ? "warn" :
    command.state === "commanding_motion" ? "good" : "");
  const detail = element("guard-detail");
  const details = waitingGoal ? [] : blocked.map(code => stopReasons[code] || code);
  if (!details.length && stopped && command.output_reason) {
    details.push(stopReasons[command.output_reason] || command.output_reason);
  }
  if (command.low_motion_response) details.push("有速度请求，实测运动较小");
  if (recovery.reason && recovery.reason !== data.goal?.failure_reason &&
      !["inactive", "following", "arrived"].includes(recovery.state)) details.push(recovery.reason);
  detail.textContent = Array.from(new Set(details)).join(" · ");
  detail.hidden = !details.length;
}

function updateGoalStatus(data) {
  const goal = data.goal;
  const active = activeGoal(goal);
  let [label, tone] = taskLabels[goal?.state] || ["尚无任务", ""];
  if (!online) [label, tone] = ["连接已断开", "warn"];
  else if (active && !data.session?.valid) [label, tone] = taskLabels.unknown;
  else if (goal?.state === "executing") {
    const phase = data.recovery?.state;
    const command = data.command;
    if (["waiting_map", "waiting_transform", "waiting_sensors", "retrying", "waiting_route", "escaping"].includes(phase)) {
      [label, tone] = [phases[phase], "warn"];
    } else if (command?.blocked?.length || ["blocked", "sdk_error"].includes(command?.state)) {
      [label, tone] = ["保护暂停", "warn"];
    }
  }
  element("goal-strip").dataset.tone = tone;
  showText("task-caption", active ? "当前目标" : goal ? "上一目标" : "目标状态");
  if (element("task-state").textContent !== label) showText("task-state", label);

  const pose = goal?.target;
  const name = goal?.name || (goal?.source === "external" ? "外部目标" : "地图目标");
  showText("task-target", validPose(pose) ? `${name} · X ${number(pose.x)} m · Y ${number(pose.y)} m · ${number(degrees(pose.yaw), 1)}°` : name);
  element("task-target").hidden = !goal;

  const progress = [];
  if (active && data.session?.valid) {
    if (finite(goal.distance_remaining)) progress.push("剩余 " + withUnit(goal.distance_remaining, "m"));
    if (finite(goal.eta_s) && goal.eta_s > 0) progress.push("预计 " + withUnit(goal.eta_s, "s", 0));
  }
  showText("goal-distance", progress.join(" · "));
  element("goal-distance").hidden = !progress.length;
  const reason = goal?.failure_reason || "";
  if (element("goal-reason").textContent !== reason) showText("goal-reason", reason);
  element("goal-reason").hidden = !reason;
}

function updateDiagnostics(data) {
  const command = data.command || {};
  const sdk = command.control_diagnostics || {};
  const points = command.collision_observation?.nearest_points || [];
  const nearest = points.length ? Math.hypot(...points[0].slice(0, 2)) : null;
  const fitted = data.localization?.fitness_m2;
  showText("localization-fitness", withUnit(fitted, "m²", 4));
  showText("localization-inliers", percent(data.localization?.inlier_ratio, 1));
  showText("guard-scale", percent(command.collision_guard_scale, 0));
  showText("nearest-obstacle", withUnit(nearest, "m"));
  showText("localization-age", withUnit(command.stamp_age_s?.localization, "s", 3));
  showText("cloud-age", withUnit(command.stamp_age_s?.cloud, "s", 3));
  showText("sdk-frequency", withUnit(sdk.send_hz, "Hz", 1));
  showText("sdk-fsm", finite(sdk.fsm_id) ? String(sdk.fsm_id) : "—");
  const mode = data.session?.mode;
  showText("sdk-state", sdk.last_code != null ? "SDK 返回 " + sdk.last_code :
    mode === "hardware" ? "等待实机发送" : mode === "simulation" ? "仿真执行保护后指令" :
    mode === "dry_run" ? "拟运行速度" : "等待速度数据");

  const params = data.parameters || {};
  const limits = params.limits || {};
  const planners = { smac_2d: "Smac 2D", navfn: "NavFn", rpp: "RPP", mppi: "MPPI" };
  showText("param-planner", params.global_planner ?
    (planners[params.global_planner] || params.global_planner) + " / " +
    (planners[params.local_planner] || params.local_planner || "—") : "—");
  showText("param-frequency", withUnit(params.controller_frequency, "Hz", 1));
  showText("param-forward", withUnit(limits.forward, "m/s"));
  showText("param-reverse", withUnit(limits.reverse, "m/s"));
  showText("param-lateral", withUnit(limits.lateral, "m/s"));
  showText("param-yaw", withUnit(limits.yaw, "rad/s"));
  showText("param-xy-tolerance", withUnit(params.xy_goal_tolerance, "m"));
  showText("param-yaw-tolerance", withUnit(params.yaw_goal_tolerance, "rad"));
  showText("param-reaction", withUnit(params.collision_guard?.reaction_time, "s"));
  showText("param-padding", withUnit(params.collision_guard?.padding, "m"));
}

function speeds(data) {
  const command = data.command || {};
  const direct = data.velocities || {};
  return {
    measured: data.odom ? [data.odom.vx, data.odom.vy, data.odom.wz] : command.measured_velocity,
    controller: direct.controller,
    request: direct.request ?? command.input,
    approved: direct.approved ?? command.output,
    sdk: command.control_diagnostics?.last_velocity,
  };
}

function updateSpeed(values) {
  for (const [key, cells] of speedRows) {
    cells.forEach((cell, index) => { cell.textContent = number(values[key]?.[index], 3); });
  }
  const now = performance.now();
  samples.push({ stamp: now, values });
  while (samples.length && samples[0].stamp < now - chartWindow) samples.shift();
}

function updateDashboard() {
  updateArms();
  const data = online ? snapshot : {};
  const session = data.session;
  showText("connection", !online ? "连接已断开" : session?.valid ? "已连接导航" : "等待导航");
  element("connection-badge").dataset.tone = !online ? "bad" : session?.valid ? "good" : "warn";
  badge("mode", ...(modes[session?.mode] || ["待连接"]));
  const mapLabels = {simulation_normal:"普通仿真", simulation_complex:"复杂仿真", simulation_305:"305 仿真"};
  showText("scene", mapLabels[session?.map_name] || session?.map_name || "—");
  element("scene").title = session?.map_name || "";
  element("pose-heading").setAttribute("transform", "rotate(" + (finite(data.pose?.yaw) ? -degrees(data.pose.yaw) : 0) + " 20 20)");
  element("pose-heading").parentNode.toggleAttribute("hidden", !validPose(data.pose));
  if (validPose(data.pose) && currentGrid()) {
    const now = performance.now(), last = trail.at(-1);
    if (!last || Math.hypot(last.x-data.pose.x, last.y-data.pose.y) > .025)
      trail.push({...data.pose, stamp:now});
    while (trail.length && (trail.length > 600 || now-trail[0].stamp > 120000)) trail.shift();
    if (followingRobot && camera) { camera.x=data.pose.x; camera.y=data.pose.y; }
  }
  showText("pose-x", number(data.pose?.x));
  showText("pose-y", number(data.pose?.y));
  showText("pose-yaw", finite(data.pose?.yaw) ? number(degrees(data.pose.yaw), 1) : "—");
  updateGoalStatus(data);
  updateStations(data.stations || []);
  updateHealth(data);
  updateDiagnostics(data);
  const liveSpeed = speeds(data);
  updateSpeed(liveSpeed);
  const mapEmpty = element("map-empty");
  mapEmpty.hidden = Boolean(grid);
  if (!grid) {
    mapEmpty.querySelector("strong").textContent = online ? "连接导航后，地图会显示在这里" : "网页服务连接已断开";
    mapEmpty.querySelector("span:last-child").textContent = gridError || (online ?
      "点击右上角启动导航，或连接已有导航会话。" : "检查启动网页的终端，页面会自动尝试重新连接。");
  }
  element("map-title").title = grid ? grid.width + " × " + grid.height + " · " + number(grid.resolution, 3) + " m/格" : "";
  updateControls();
  drawMap();
  drawTrend();
}

function setTarget(pose, name = "", writeFields = true) {
  selected = validPose(pose) ? { x: pose.x, y: pose.y, yaw: wrapAngle(pose.yaw) } : null;
  selectedName = name;
  preview = null;
  if (writeFields) {
    targetInputs[0].value = selected ? number(selected.x, 3) : "";
    targetInputs[1].value = selected ? number(selected.y, 3) : "";
    targetInputs[2].value = selected ? number(degrees(selected.yaw), 1) : "";
  }
  stationSelect.value = name;
  feedback("feedback");
  updateControls();
  drawMap();
}

function canvasContext(canvas) {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  const ratio = Math.min(2, window.devicePixelRatio || 1);
  const pixelWidth = Math.round(width * ratio);
  const pixelHeight = Math.round(height * ratio);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  const context = canvas.getContext("2d");
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.clearRect(0, 0, width, height);
  return { context, width, height };
}

function makeGrid(map) {
  const { width, height, resolution, origin } = map;
  const cells = atob(map.data);
  const raster = document.createElement("canvas");
  raster.width = width;
  raster.height = height;
  const context = raster.getContext("2d");
  const image = context.createImageData(width, height);
  const stride = width * height;
  for (let cell = 0; cell < stride; cell++) {
    const occupancy = cells.charCodeAt(cell);
    const offset = cell * 4;
    if (occupancy === 255) {
      image.data[offset] = 226;
      image.data[offset + 1] = 234;
      image.data[offset + 2] = 238;
    } else {
      const factor = occupancy / 100;
      image.data[offset] = 249 - factor * 141;
      image.data[offset + 1] = 251 - factor * 121;
      image.data[offset + 2] = 252 - factor * 111;
    }
    image.data[offset + 3] = 255;
  }
  context.putImageData(image, 0, 0);
  return { ...map, resolution, origin, raster };
}

function worldPoint(localX, localY) {
  const { x, y, yaw } = grid.origin;
  return [x + Math.cos(yaw) * localX - Math.sin(yaw) * localY,
    y + Math.sin(yaw) * localX + Math.cos(yaw) * localY];
}

function screenPoint(x, y) {
  return [mapCanvas.clientWidth / 2 + (x - camera.x) * camera.scale,
    mapCanvas.clientHeight / 2 - (y - camera.y) * camera.scale];
}

function mapPoint(x, y) {
  return { x: camera.x + (x - mapCanvas.clientWidth / 2) / camera.scale,
    y: camera.y - (y - mapCanvas.clientHeight / 2) / camera.scale };
}

function withinGrid(x, y) {
  const yaw = grid.origin.yaw;
  const dx = x - grid.origin.x;
  const dy = y - grid.origin.y;
  const gridX = (Math.cos(yaw) * dx + Math.sin(yaw) * dy) / grid.resolution;
  const gridY = (-Math.sin(yaw) * dx + Math.cos(yaw) * dy) / grid.resolution;
  return gridX >= 0 && gridX < grid.width && gridY >= 0 && gridY < grid.height;
}

function fitMap() {
  if (!grid || !mapCanvas.clientWidth || !mapCanvas.clientHeight) return;
  followingRobot = false;
  element("center-robot").setAttribute("aria-pressed", false);
  const width = grid.width * grid.resolution;
  const height = grid.height * grid.resolution;
  const angle = grid.origin.yaw;
  const boxWidth = Math.abs(Math.cos(angle)) * width + Math.abs(Math.sin(angle)) * height;
  const boxHeight = Math.abs(Math.sin(angle)) * width + Math.abs(Math.cos(angle)) * height;
  const [x, y] = worldPoint(width / 2, height / 2);
  const scale = Math.max(.5, Math.min((mapCanvas.clientWidth - 32) / boxWidth,
    (mapCanvas.clientHeight - 32) / boxHeight));
  camera = { x, y, scale };
  mapSize = {width: mapCanvas.clientWidth, height: mapCanvas.clientHeight};
  drawMap();
}

function zoomMap(factor, px = mapCanvas.clientWidth / 2, py = mapCanvas.clientHeight / 2) {
  if (!camera) return;
  const prior = mapPoint(px, py);
  camera.scale = Math.min(900, Math.max(.75, camera.scale * factor));
  const after = mapPoint(px, py);
  camera.x += prior.x - after.x;
  camera.y += prior.y - after.y;
  drawMap();
}

function drawWorldLine(context, points, color, width, dash = []) {
  if (!points?.length) return;
  context.strokeStyle = color;
  context.lineWidth = width;
  context.lineJoin = "round";
  context.lineCap = "round";
  context.setLineDash(dash);
  context.beginPath();
  for (const [x, y] of points) {
    context.lineTo(...screenPoint(x, y));
  }
  context.stroke();
  context.setLineDash([]);
}

function annotation(context, text, x, y, color = "#435e6b") {
  context.font = "600 13px Inter, Microsoft YaHei, sans-serif";
  context.textBaseline = "middle";
  context.lineJoin = "round";
  context.lineWidth = 3;
  context.strokeStyle = "#f6f9fa";
  context.strokeText(text, x, y);
  context.fillStyle = color;
  context.fillText(text, x, y);
}

function drawTarget(context, pose, color) {
  if (!validPose(pose)) return;
  const [x, y] = screenPoint(pose.x, pose.y);
  context.save();
  context.translate(x, y);
  context.rotate(-pose.yaw);
  const footprint = snapshot.parameters?.planning_footprint;
  if (footprint?.length) {
    context.beginPath();
    for (const [fx, fy] of footprint) context.lineTo(fx * camera.scale, -fy * camera.scale);
    context.closePath();
    context.fillStyle = color + "20";
    context.strokeStyle = color;
    context.lineWidth = 2;
    context.setLineDash([5, 3]);
    context.fill();
    context.stroke();
    context.setLineDash([]);
  }
  context.strokeStyle = color;
  context.fillStyle = color;
  context.lineWidth = 2;
  context.beginPath();
  context.arc(0, 0, 8, 0, 2 * Math.PI);
  context.moveTo(8, 0);
  context.lineTo(26, 0);
  context.moveTo(20, -5);
  context.lineTo(26, 0);
  context.lineTo(20, 5);
  context.stroke();
  context.restore();
}

function drawRobot(context, pose) {
  if (!validPose(pose)) return;
  const [x, y] = screenPoint(pose.x, pose.y);
  const footprint = snapshot.parameters?.footprint;
  context.save();
  context.translate(x, y);
  context.fillStyle = "#087f7814";
  context.strokeStyle = "#087f7840"; context.lineWidth = 1;
  context.beginPath();context.arc(0,0,21,0,2*Math.PI);context.fill();context.stroke();
  context.rotate(-pose.yaw);
  // Footprint uses the real dimensions; the arrow remains legible when zoomed out.
  if (footprint?.length) {
    context.beginPath();
    for (const [fx, fy] of footprint) context.lineTo(fx * camera.scale, -fy * camera.scale);
    context.closePath();
    context.fillStyle = "#0c847a30"; context.fill();
    context.strokeStyle = "#087f78"; context.lineWidth = 2; context.stroke();
  }
  const nose = Math.max(25, .55 * camera.scale);
  context.beginPath(); context.moveTo(0, 0); context.lineTo(nose, 0);
  context.strokeStyle = "#087f78"; context.lineWidth = 2;
  context.setLineDash([4, 4]); context.stroke(); context.setLineDash([]);
  context.beginPath(); context.moveTo(12, 0); context.lineTo(-7, -7);
  context.lineTo(-4, 0); context.lineTo(-7, 7); context.closePath();
  context.fillStyle = "#087f78"; context.fill();
  context.strokeStyle = "white"; context.lineWidth = 2; context.stroke();
  context.restore();
  annotation(context, "G1", x + 17, y - Math.max(22, .4 * camera.scale), "#08735e");
}

function drawScale(context, width, height) {
  const approximate = 86 / camera.scale;
  const magnitude = 10 ** Math.floor(Math.log10(approximate));
  const distance = [1, 2, 5].map(step => step * magnitude).filter(step => step <= approximate).pop() || magnitude;
  const length = distance * camera.scale;
  const y = height - 18;
  context.strokeStyle = "#6c8795";
  context.lineWidth = 1;
  context.beginPath();
  context.moveTo(16, y - 5);
  context.lineTo(16, y);
  context.lineTo(16 + length, y);
  context.lineTo(16 + length, y - 5);
  context.stroke();
  annotation(context, number(distance, distance < .1 ? 2 : distance < 1 ? 1 : 0) + " m", 16, y - 13);
  const x = width - 26;
  context.strokeStyle = "#6c8795";
  context.beginPath();
  context.moveTo(x, y);
  context.lineTo(x, y - 20);
  context.lineTo(x - 5, y - 14);
  context.moveTo(x, y - 20);
  context.lineTo(x + 5, y - 14);
  context.stroke();
  annotation(context, "Y+", x - 8, y - 30);
  context.beginPath(); context.moveTo(x - 34, y); context.lineTo(x, y);
  context.lineTo(x - 5, y - 4); context.stroke();
  annotation(context, "X+", x - 40, y + 10);
}

function drawMap() {
  if (currentView !== "navigation") return;
  const { context, width, height } = canvasContext(mapCanvas);
  if (!grid || !camera || !width) return;
  const [originX, originY] = screenPoint(grid.origin.x, grid.origin.y);
  const scale = grid.resolution * camera.scale;
  context.save();
  context.translate(originX, originY);
  context.rotate(-grid.origin.yaw);
  context.scale(scale, -scale);
  context.imageSmoothingEnabled = false;
  context.drawImage(grid.raster, 0, 0);
  context.restore();

  const data = online && currentGrid() ? snapshot : {};
  for (const [x, y] of layers.obstacles ? data.obstacles || [] : []) {
    const [px, py] = screenPoint(x, y);
    context.fillStyle = "#d85b4e";
    context.fillRect(px - 1.4, py - 1.4, 2.8, 2.8);
  }
  if (layers.trail && online) drawWorldLine(context, trail.map(p => [p.x, p.y]), "#5e827a80", 2, [2, 3]);
  if (layers.path) {
    drawWorldLine(context, data.path, "#219eac22", 7);
    drawWorldLine(context, data.path, "#168e9f", 2.5);
  }
  drawWorldLine(context, preview?.path, "#c38227", 2, [5, 5]);
  for (const station of layers.stations ? data.stations || [] : []) {
    const [x, y] = screenPoint(station.x, station.y);
    context.save();
    context.translate(x, y);
    context.rotate(Math.PI / 4);
    context.fillStyle = "#8269b0";
    context.fillRect(-4, -4, 8, 8);
    context.restore();
    if (camera.scale >= 18 && (!validPose(data.pose) ||
        Math.hypot(station.x - data.pose.x, station.y - data.pose.y) * camera.scale > 55))
      annotation(context, station.name, x + 9, y - 9, "#7054a1");
  }
  const draft = gesture?.draft || selected;
  if (activeGoal(data.goal)) {
    drawTarget(context, data.goal.target, "#168e9f");
  } else if (draft && currentGrid()) {
    drawTarget(context, draft, "#ba7516");
  } else if (data.goal?.state === "aborted") {
    drawTarget(context, data.goal.target, "#b64343");
  }
  drawRobot(context, data.pose);
  drawScale(context, width, height);
}

function drawTrend() {
  if (currentView !== "diagnostics") return;
  const { context, width, height } = canvasContext(trendCanvas);
  if (!width || !height) return;
  const left = 45;
  const right = width - 12;
  const top = 11;
  const bottom = height - 26;
  const now = performance.now();
  const rows = samples.filter(sample => sample.stamp >= now - chartWindow);
  const cuts = rows.flatMap(row => Object.values(row.values).map(vector => vector?.[axis])).filter(finite);
  const high = Math.max(.10, Math.ceil(Math.max(0, ...cuts.map(Math.abs)) * 10) / 10);
  const y = value => (top + bottom) / 2 - (value / high) * (bottom - top) / 2;
  const x = stamp => right - (now - stamp) / chartWindow * (right - left);
  context.font = "12px Consolas, monospace";
  context.textAlign = "right";
  context.textBaseline = "middle";
  context.lineWidth = 1;
  const formatted = [high, 0, -high];
  for (const level of formatted) {
    const yy = Math.floor(y(level)) + .5;
    context.strokeStyle = level === 0 ? "#a8bac3" : "#e1e8ec";
    context.fillStyle = "#6c8290";
    context.beginPath();
    context.moveTo(left, yy);
    context.lineTo(right, yy);
    context.stroke();
    context.fillText(number(level, 1), left - 6, yy);
  }
  for (const sec of [30, 20, 10, 0]) {
    const xx = x(now - sec * 1000);
    context.strokeStyle = "#e1e8ec";
    context.beginPath();
    context.moveTo(xx, top);
    context.lineTo(xx, bottom);
    context.stroke();
    context.textAlign = sec === 0 ? "right" : "center";
    context.fillText(sec === 0 ? "现在" : "-" + sec + "s", xx, bottom + 13);
  }
  if (!cuts.length) {
    context.fillStyle = "#6c8290";
    context.font = "14px Inter, Microsoft YaHei, sans-serif";
    context.textAlign = "center";
    context.fillText("等待速度数据", (left + right) / 2, (top + bottom) / 2 - 9);
    return;
  }
  for (const [key, color] of Object.entries(chartColors)) {
    context.strokeStyle = color;
    context.lineWidth = key === "measured" ? 2 : 1.45;
    context.beginPath();
    let previous = null;
    for (const row of rows) {
      const value = row.values[key]?.[axis];
      if (!finite(value)) {
        previous = null;
      } else {
        const px = x(row.stamp);
        const py = y(value);
        if (previous === null || row.stamp - previous > 900) context.moveTo(px, py);
        else context.lineTo(px, py);
        previous = row.stamp;
      }
    }
    context.stroke();
  }
}

function canvasPointer(event) {
  const bounds = mapCanvas.getBoundingClientRect();
  return { x: event.clientX - bounds.left, y: event.clientY - bounds.top };
}

mapCanvas.addEventListener("pointerdown", event => {
  if (!camera || gesture || ![0, 1, 2].includes(event.button)) return;
  const from = canvasPointer(event);
  const pan = panMode || element("target-editor").hidden || event.button !== 0 || event.shiftKey;
  if (!pan && (!online || !currentGrid())) return;
  const start = mapPoint(from.x, from.y);
  if (!pan && !withinGrid(start.x, start.y)) return;
  const yaw = selected?.yaw ?? snapshot.pose?.yaw ?? 0;
  gesture = { pointer: event.pointerId, from, pan, start, draft: pan ? null : { ...start, yaw },
    cameraX: camera.x, cameraY: camera.y, yaw };
  mapCanvas.setPointerCapture(event.pointerId);
  event.preventDefault();
  drawMap();
});

mapCanvas.addEventListener("pointermove", event => {
  if (!gesture || gesture.pointer !== event.pointerId) return;
  const to = canvasPointer(event);
  const dx = to.x - gesture.from.x;
  const dy = to.y - gesture.from.y;
  if (gesture.pan) {
    followingRobot = false;
    element("center-robot").setAttribute("aria-pressed", false);
    camera.x = gesture.cameraX - dx / camera.scale;
    camera.y = gesture.cameraY + dy / camera.scale;
  } else {
    gesture.draft.yaw = Math.hypot(dx, dy) >= 5 ? Math.atan2(-dy, dx) : gesture.yaw;
  }
  drawMap();
});

for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) {
  mapCanvas.addEventListener(name, event => {
    if (!gesture || gesture.pointer !== event.pointerId) return;
    const draft = name === "pointerup" ? gesture.draft : null;
    gesture = null;
    if (draft) setTarget(draft);
    else drawMap();
  });
}

mapCanvas.addEventListener("wheel", event => {
  if (!grid) return;
  event.preventDefault();
  const { x, y } = canvasPointer(event);
  zoomMap(event.deltaY < 0 ? 1.16 : 1 / 1.16, x, y);
}, { passive: false });
mapCanvas.addEventListener("contextmenu", event => event.preventDefault());
element("zoom-in").addEventListener("click", () => zoomMap(1.25));
element("zoom-out").addEventListener("click", () => zoomMap(.8));
element("fit-map").addEventListener("click", fitMap);
for (const id of ["pan-map", "select-map"]) {
  element(id).addEventListener("click", () => {
    panMode = id === "pan-map";
    updateControls();
  });
}
element("center-robot").addEventListener("click", () => {
  if (!camera || !validPose(snapshot.pose)) return;
  followingRobot = !followingRobot;
  element("center-robot").setAttribute("aria-pressed", followingRobot);
  if (followingRobot) {
    camera.x = snapshot.pose.x; camera.y = snapshot.pose.y;
    camera.scale = Math.max(camera.scale, 70);
  }
  drawMap();
});
for (const input of document.querySelectorAll("[data-layer]")) {
  input.addEventListener("change", () => { layers[input.dataset.layer] = input.checked; drawMap(); });
}

stationSelect.addEventListener("change", event => {
  const station = snapshot.stations?.find(item => item.name === event.target.value);
  setTarget(station, station?.name);
});

function stationScope() {
  return { session_id: snapshot.session?.id, map_revision: snapshot.map_revision,
    map_sha256: snapshot.session?.map_sha256 };
}

function openStationDialog(source) {
  stationDraft = { ...stationScope(), ...(source === "target" ? selected : {}), source };
  showText("station-dialog-title", source === "target" ? "保存选点" : "保存当前位置");
  element("station-name").value = source === "target" ? selectedName : "";
  feedback("station-dialog-feedback");
  stationDialog.showModal();
}

async function editStation(action, data) {
  stationPending = true;
  element("station-save").disabled = true;
  updateControls();
  try {
    const result = await request("/api/stations/" + action, data);
    if (action === "save") stationDialog.close();
    if (data.session_id !== snapshot.session?.id) return;
    snapshot.stations = result.stations;
    updateStations(result.stations);
    if (action === "save") {
      const point = result.stations.find(item => item.name === data.name);
      setTarget(point, point?.name);
      element("tab-station").click();
      feedback("feedback", "已保存「" + data.name + "」");
    } else {
      if (selectedName === data.name) setTarget(null);
      feedback("feedback", "已删除「" + data.name + "」");
    }
  } catch (error) {
    feedback(stationDialog.open ? "station-dialog-feedback" : "feedback", error.message, true);
  } finally {
    stationPending = false;
    element("station-save").disabled = false;
    updateControls();
    drawMap();
  }
}

element("save-station-target").addEventListener("click", () => openStationDialog("target"));
element("save-station-current").addEventListener("click", () => openStationDialog("current"));
element("station-close").addEventListener("click", () => stationDialog.close());
element("station-form").addEventListener("submit", event => {
  event.preventDefault();
  const name = element("station-name").value.trim();
  if (!name) {
    feedback("station-dialog-feedback", "请输入点位名称", true);
    return;
  }
  const replace = snapshot.stations?.some(item => item.name === name) === true;
  if (replace && !window.confirm("更新「" + name + "」的位姿？")) return;
  editStation("save", { ...stationDraft, name, replace });
});
element("delete-station").addEventListener("click", () => {
  const name = stationSelect.value;
  if (window.confirm("删除「" + name + "」？")) editStation("delete", { ...stationScope(), name });
});

element("coordinate-form").addEventListener("submit", event => { event.preventDefault(); });
element("coordinate-form").addEventListener("input", () => {
  const [x, y, yaw] = targetInputs.map(input => input.valueAsNumber);
  setTarget({ x, y, yaw: radians(yaw) }, "", false);
});

for (const button of document.querySelectorAll("[data-target]")) {
  button.addEventListener("click", () => {
    for (const tab of document.querySelectorAll("[data-target]")) {
      const chosen = tab === button;
      tab.setAttribute("aria-selected", chosen);
      tab.tabIndex = chosen ? 0 : -1;
      element("target-" + tab.dataset.target).hidden = !chosen;
    }
    updateControls();
  });
  button.addEventListener("keydown", event => {
    if (!["ArrowLeft", "ArrowRight", "Home", "End"].includes(event.key)) return;
    event.preventDefault();
    const tabs = [...document.querySelectorAll("[data-target]")];
    const next = event.key === "Home" ? tabs[0] : event.key === "End" ? tabs.at(-1) :
      tabs[(tabs.indexOf(button) + (event.key === "ArrowLeft" ? tabs.length - 1 : 1)) % tabs.length];
    next.click(); next.focus();
  });
}
element("relative-form").addEventListener("input", () => setTarget(null));
element("relative-form").addEventListener("submit", event => {
  event.preventDefault();
  const distance = element("relative-distance").valueAsNumber;
  if (!online || !currentGrid() || !validPose(snapshot.pose) || !finite(distance) || distance < 0) return;
  const direction = wrapAngle(snapshot.pose.yaw + radians(Number(element("relative-direction").value)));
  const target = {
    x: snapshot.pose.x + distance * Math.cos(direction),
    y: snapshot.pose.y + distance * Math.sin(direction),
    yaw: element("relative-keep-heading").checked ? snapshot.pose.yaw : direction,
  };
  if (!withinGrid(target.x, target.y)) {
    feedback("feedback", "目标超出当前地图，请减小距离或调整方向。", true);
    return;
  }
  setTarget(target);
});

const speedFields = ["max_forward_speed", "max_lateral_speed", "max_yaw_speed"];
const plannerFields = ["global_planner", "local_planner"];
let savedSettings = null;
function renderSettings(data) {
  savedSettings = data;
  element("saved-map").replaceChildren(...data.maps.map(name => new Option(name, name)));
  if (!data.maps.includes(data.map_name))
    element("saved-map").add(new Option(data.map_name + "（尚未建图）", data.map_name));
  element("saved-map").value = data.map_name;
  for (const key of speedFields) element("setting-" + key).value = data.speeds[key];
  for (const key of plannerFields) element("setting-" + key).value = data.planners[key];
  showText("settings-limits", "速度限幅：前进 " + number(data.limits.forward) + "、后退 " +
    number(data.limits.reverse) + "、横移 " + number(data.limits.lateral) +
    " m/s，转向 " + number(data.limits.yaw) + " rad/s。");
}
async function loadSettings() {
  try { renderSettings(await request("/api/settings")); feedback("settings-feedback"); }
  catch (error) { feedback("settings-feedback", error.message, true); }
}
element("reload-settings").addEventListener("click", loadSettings);
element("settings-form").addEventListener("submit", async event => {
  event.preventDefault();
  if (!savedSettings) return;
  element("save-settings").disabled = true;
  const speeds = Object.fromEntries(speedFields.map(key => [key, element("setting-" + key).valueAsNumber]));
  const planners = Object.fromEntries(plannerFields.map(key => [key, element("setting-" + key).value]));
  try {
    const mapName = snapshot.runtime?.simulation ? undefined : element("saved-map").value;
    renderSettings(await request("/api/settings", {version: savedSettings.version, map_name: mapName, speeds, planners}));
    feedback("settings-feedback", "已保存。点「应用并重启」后生效。");
  } catch (error) { feedback("settings-feedback", error.message, true); }
  finally { element("save-settings").disabled = false; }
});
let runtimeInitialized = false;
let sessionPending = false;
function updateRuntime() {
  const runtime = snapshot.runtime;
  if (!runtime) return;
  const session = runtime.session || {};
  const busy = sessionPending || runtime.operation || (session.running && session.phase === "stopping");
  element("session-start").hidden = !!session.running;
  element("session-start").disabled = !online || !runtime.can_start || !!busy;
  element("session-start").textContent = runtime.simulation ? "启动仿真" : "启动导航";
  element("session-finish").hidden = !session.running;
  element("session-finish").disabled = !online || !runtime.can_finish || !!busy;
  element("session-apply").disabled = !online || !!busy;
  element("session-apply").textContent = session.running ? "应用并重启" : (runtime.simulation ? "启动仿真" : "启动导航");
  element("runtime-simulation-options").hidden = !runtime.simulation;
  element("runtime-locomotion-label").hidden = !runtime.simulation;
  element("runtime-locomotion").hidden = !runtime.simulation;
  element("runtime-people-label").hidden = !runtime.simulation;
  element("runtime-gui-label").hidden = !runtime.simulation;
  element("simulation-scene-settings").hidden = !runtime.simulation;
  element("hardware-map-settings").hidden = runtime.simulation;
  element("saved-map").disabled = runtime.simulation;
  if (!runtimeInitialized) {
    const options = session.options || {};
    for (const [id, key] of [["runtime-people", "pedestrians"], ["runtime-gui", "gui"]]) {
      if (options[key] != null) element(id).checked = options[key] === true || options[key] === "true" || options[key] === "auto";
    }
    if (options.scene) element("simulation-scene").value = options.scene;
    if (options.locomotion) element("runtime-locomotion").value = options.locomotion;
    runtimeInitialized = true;
  }
  showText("simulation-map-path", "地图文件：maps/simulation_" + element("simulation-scene").value + "/");
  const report = session.report || {};
  let label = session.running ? "导航运行中" : "导航未启动";
  if (session.id && !session.running) label = report.phase === "ready" ? "本轮已结束 · 报告已生成" : (session.report_enabled ? "本轮已结束 · 正在生成报告" : "本轮已结束");
  if (report.phase === "failed") label = "本轮已结束 · 报告生成失败：" + report.error;
  if (busy) label = runtime.operation === "starting" ? "正在启动导航…" : "正在停止导航并保存报告…";
  if (runtime.error) label = runtime.error;
  if (!online) label = "网页连接中断，正在重新连接";
  showText("session-state", label);
  const link = element("session-report");
  link.hidden = !report.url || !!busy || session.running;
  if (report.url) link.href = report.url;
  const download = element("session-download");
  download.hidden = link.hidden;
  if (report.url && session.id) {
    download.href = "/session-bundle/" + session.id + ".zip";
    download.download = "g1_report_" + session.id + ".zip";
    if (!download.hidden && sessionStorage.getItem("report-download-session") === session.id) {
      download.click();
      sessionStorage.removeItem("report-download-session");
      feedback("runtime-feedback", "报告已生成，已发起下载");
    }
  }
}
function runtimeOptions() {
  return snapshot.runtime.simulation ? {scene: element("simulation-scene").value,
    locomotion: element("runtime-locomotion").value, pedestrians: element("runtime-people").checked,
    gui: element("runtime-gui").checked} : {};
}
async function sessionAction(action) {
  const runtime = snapshot.runtime;
  if (!runtime || sessionPending) return;
  sessionPending = true;
  for (const id of ["session-start", "session-finish", "session-apply"]) element(id).disabled = true;
  try {
    await request("/api/session/" + action, {session_id: runtime.session?.id, options: runtimeOptions()});
    if (action === "finish" && runtime.session?.id && !runtime.simulation)
      sessionStorage.setItem("report-download-session", runtime.session.id);
    setTarget(null);
    feedback("runtime-feedback", action === "finish" ? "正在结束本轮导航" : "正在应用启动设置");
  } catch (error) { feedback("runtime-feedback", error.message, true); feedback("feedback", error.message, true); }
  finally { sessionPending = false; await refreshState(); }
}
element("session-start").addEventListener("click", () => sessionAction("start"));
element("session-finish").addEventListener("click", () => sessionAction("finish"));
element("session-apply").addEventListener("click", () => sessionAction(snapshot.runtime?.session?.running ? "restart" : "start"));

const armPhases = {takeover: "接管双臂和腰部", reach: "前伸", sweep: "腕部横移", hold: "保持",
  approach: "移到取管位上方", align: "下探对准", grasp: "模拟取管", transfer: "提起并移到放置位",
  place: "模拟放管", withdraw: "抬手离台", backoff: "退出桌沿",
  return: "收臂", release: "释放控制权"};
const armResults = {succeeded: "测试完成", stopped: "测试已停止", interrupted: "测试已中断"};
let armPending = false;
function updateArms() {
  const arm = snapshot.arms || {};
  const panel = element("arm-panel");
  panel.hidden = !arm.session_id;
  if (panel.hidden) return;
  const changingSession = sessionPending || Boolean(snapshot.runtime?.operation);
  element("arm-start").disabled = !online || !arm.ready || armPending || changingSession;
  element("arm-stop").disabled = !online || !arm.active || armPending;
  element("arm-demo").disabled = arm.active || armPending;
  showText("arm-state", arm.active ? (arm.phase_label || armPhases[arm.phase] || "测试中") :
    (arm.ready ? (armResults[arm.result] || "可启动独立手臂测试") : arm.reason));
  if (arm.result === "interrupted" && arm.message) showText("arm-state", "测试已中断：" + arm.message);
  const metrics = arm.metrics;
  element("arm-metrics").hidden = !metrics;
  if (metrics) showText("arm-metrics", `最大倾角 ${metrics.peak_tilt_deg.toFixed(1)}° · 最大偏移 ${metrics.peak_drift_cm.toFixed(1)} cm`);
  const report = element("arm-report");
  report.hidden = !arm.report || arm.active;
  if (!report.hidden) report.href = `/arm-reports/${encodeURIComponent(arm.session_id)}/report.html`;
}

async function armAction(action) {
  armPending = true;
  updateArms();
  try {
    await request(`/api/arms/${action}`, {session_id: snapshot.arms.session_id, demo: element("arm-demo").value});
    element("arm-feedback").hidden = true;
  } catch (error) { feedback("arm-feedback", error.message, true); }
  finally { armPending = false; await refreshState(); }
}
element("arm-start").addEventListener("click", () => armAction("run"));
element("arm-stop").addEventListener("click", () => armAction("stop"));

function goalPayload(pose, name) {
  return {
    ...pose,
    name,
    map_revision: snapshot.map_revision,
    map_sha256: snapshot.session?.map_sha256,
  };
}

async function submit(action) {
  const target = selected;
  const originalRevision = snapshot.map_revision;
  const payload = action === "cancel" ? { goal_id: snapshot.goal.id } : goalPayload(target, selectedName);
  pending = true;
  updateControls();
  feedback("feedback", {
    preview: "正在计算路线…", start: "正在提交导航任务…", cancel: "正在申请取消…",
  }[action]);
  try {
    // Planning may wait up to 4 s for acceptance plus 8 s for its result.
    const result = await request("/api/" + action, payload, action === "preview" ? 15000 : 8000);
    if (action === "preview") {
      if (target !== selected || originalRevision !== snapshot.map_revision) return;
      preview = result;
      feedback("feedback");
    } else {
      feedback("feedback");
      if (action === "start") preview = null;
    }
  } catch (error) {
    feedback("feedback", error.message || "操作失败", true);
  } finally {
    pending = false;
    updateControls();
    drawMap();
  }
}

for (const action of ["preview", "start", "cancel"]) {
  element(action).addEventListener("click", () => submit(action));
}

element("trend-axis").addEventListener("click", event => {
  if (!event.target.matches("button[data-axis]")) return;
  axis = Number(event.target.dataset.axis);
  for (const button of element("trend-axis").querySelectorAll("button")) {
    button.setAttribute("aria-pressed", Number(button.dataset.axis) === axis);
  }
  trendCanvas.setAttribute("aria-label", "近三十秒的" + event.target.textContent + "速度趋势");
  showText("trend-unit", "近 30 秒 · " + (axis === 2 ? "rad/s" : "m/s"));
  drawTrend();
});

async function loadReports() {
  const list = element("reports");
  try {
    const data = await request("/api/reports", undefined, 4000);
    const reports = (data.reports || []).filter(report => /^\/(?!\/)/.test(report.url));
    list.replaceChildren(...reports.map(report => {
      const item = document.createElement("li");
      const link = document.createElement("a");
      link.href = report.url;
      link.target = "_blank";
      link.rel = "noopener";
      const name = document.createElement("span");
      name.className = "report-name";
      const parts = /^(\d{4}-\d{2}-\d{2})_(\d{2})-(\d{2})-(\d{2})_(.*)$/.exec(report.name);
      if (parts) {
        name.textContent = parts[5];
        const date = document.createElement("small");
        date.textContent = parts[1] + " · " + parts[2] + ":" + parts[3] + ":" + parts[4];
        name.append(date);
      } else name.textContent = report.name;
      const open = document.createElement("span");
      open.className = "report-open";
      open.textContent = "打开报告";
      link.append(name, open);
      item.append(link);
      return item;
    }));
    if (reports.length) return;
    const empty = document.createElement("li");
    empty.className = "empty-copy";
    empty.textContent = "暂无报告。结束一轮导航后，点击刷新查看结果。";
    list.append(empty);
  } catch {
    const empty = document.createElement("li");
    empty.className = "empty-copy";
    empty.textContent = "暂时无法读取报告";
    list.replaceChildren(empty);
  }
}

async function refreshState() {
  try {
    const incoming = await request("/api/state", undefined, 3500);
    const oldRevision = snapshot.map_revision;
    const oldFingerprint = snapshot.session?.map_sha256;
    const oldGoal = snapshot.goal?.id;
    snapshot = incoming;
    online = true;
    if (activeGoal(incoming.goal) && incoming.goal.id !== oldGoal) setTarget(null);
    if (incoming.map_revision !== oldRevision || incoming.session?.map_sha256 !== oldFingerprint) {
      gesture = null;
      trail.length = 0;
      followingRobot = false;
      setTarget(null);
    }
    if (incoming.map_revision != null && incoming.map_revision !== grid?.revision) {
      try {
        const map = await request("/api/map", undefined, 4000);
        grid = map ? makeGrid(map) : null;
        camera = null;
        gridError = "";
        fitMap();
      } catch (error) {
        grid = null;
        gridError = error.message || "地图读取失败";
      }
    }
  } catch {
    online = false;
  } finally {
    updateDashboard();
    updateRuntime();
  }
}

async function poll() {
  const started = performance.now();
  await refreshState();
  window.setTimeout(poll, Math.max(online ? 80 : 800, 220 - (performance.now() - started)));
}

element("refresh-reports").addEventListener("click", loadReports);
const resize = new ResizeObserver(() => {
  const width = mapCanvas.clientWidth, height = mapCanvas.clientHeight;
  if (width && height) {
    if (camera && mapSize) camera.scale *= Math.min(width / mapSize.width, height / mapSize.height);
    mapSize = { width, height };
  }
  drawMap();
  drawTrend();
});
resize.observe(mapCanvas);
resize.observe(trendCanvas);
for (const button of document.querySelectorAll("[data-guide]")) {
  button.addEventListener("click", () => {
    for (const tab of document.querySelectorAll("[data-guide]")) {
      const chosen = tab === button;
      tab.setAttribute("aria-selected", chosen);
      element("guide-" + tab.dataset.guide).hidden = !chosen;
      tab.tabIndex = chosen ? 0 : -1;
    }
  });
  button.addEventListener("keydown", event => {
    if (!["ArrowLeft", "ArrowRight", "Home", "End"].includes(event.key)) return;
    event.preventDefault();
    const tabs = [...document.querySelectorAll("[data-guide]")];
    const next = event.key === "Home" ? tabs[0] : event.key === "End" ? tabs[tabs.length - 1] :
      tabs[(tabs.indexOf(button) + (event.key === "ArrowLeft" ? tabs.length - 1 : 1)) % tabs.length];
    next.click();
    next.focus();
  });
}
for (const button of document.querySelectorAll("[data-copy]")) {
  button.addEventListener("click", async () => {
    const command = element(button.dataset.copy);
    try {
      await navigator.clipboard.writeText(command.textContent);
      button.textContent = "已复制";
    } catch {
      const range = document.createRange();
      range.selectNodeContents(command);
      const selection = window.getSelection();
      selection.removeAllRanges();
      selection.addRange(range);
      button.textContent = "已选中，请手动复制";
    }
    window.setTimeout(() => { button.textContent = "复制"; }, 2500);
  });
}
selectView();
loadReports();
poll();

element("localize").addEventListener("click", async () => {
  if (!selected || pending) return;
  pending = true;
  updateControls();
  try {
    await request("/api/localize", {...selected, session_id: snapshot.session.id, map_revision: snapshot.map_revision});
    setTarget(null);
    feedback("feedback", "当前位置已提交，等待雷达匹配。");
  } catch (error) {
    feedback("feedback", error.message, true);
  } finally {
    pending = false;
    await refreshState();
  }
});
