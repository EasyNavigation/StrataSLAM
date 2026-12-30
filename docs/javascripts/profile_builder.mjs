// The form of docs/user/profile-builder.md. `profile` writes the YAML of some choices: scripts/check_profile_builder.mjs
// checks it against samples that the core's tests load, so what the page writes is what this version accepts.

import {say} from "./spanish.mjs";

export const CAMERAS = {
  realsense: {
    label: "Intel RealSense D435i",
    rgb: "/camera/color/image_raw", depth: "/camera/aligned_depth_to_color/image_raw", info: "/camera/color/camera_info",
    near: 0.3, far: 6, imu: "/camera/imu", frame: "camera_link",
  },
  oak: {
    label: "Luxonis OAK-D Lite",
    rgb: "/oak/color/image", depth: "/oak/stereo/depth", info: "/oak/color/camera_info",
    near: 0.4, far: 6, imu: "/oak/imu", frame: "oak_base_frame",
    noise: {accel_noise_density: "1.57e-3", gyro_noise_density: "1.22e-4"},
  },
  other: {
    label: "Another RGB-D camera",
    rgb: "/camera/rgb/image_raw", depth: "/camera/depth_registered/image_raw", info: "/camera/rgb/camera_info",
    near: 0.3, far: 6,
  },
};

// The topics of the n-th camera of a kind, under a name of its own: /camera/color/image_raw -> /camera2/color/image_raw.
export const nth = (camera, n) => Object.fromEntries(["rgb", "depth", "info"].map((t) => [t + n, camera[t].replace(/^\/[^/]+/, `$&${n}`)]));
const EXTRAS = [2, 3, 4];

export const START = {
  platform: "ground", base: "base_link", place: "floors", height: "",
  lidar: "3d", scan: "/points", near: "0.5", far: "50", scans: "", along: false,
  camera: "", rgb: CAMERAS.realsense.rgb, depth: CAMERAS.realsense.depth, info: CAMERAS.realsense.info,
  cameras: "1", ...nth(CAMERAS.realsense, 2), ...nth(CAMERAS.realsense, 3), ...nth(CAMERAS.realsense, 4),
  imu: true, imuTopic: "/imu", baro: false, baroTopic: "/pressure", odom: true, odomTopic: "/odom",
  gnss: false, gnssTopic: "/gps/fix", fine: false,
};

const TOPIC = /^\/?[A-Za-z][A-Za-z0-9_]*(\/[A-Za-z][A-Za-z0-9_]*)*$/, FRAME = /^[A-Za-z0-9_][A-Za-z0-9_\/.-]*$/;
const number = (text) => (/^\d+([.,]\d+)?$/.test(String(text).trim()) ? Number(String(text).trim().replace(",", ".")) : NaN);

const list = (text) => String(text).split(/[\s,]+/).filter(Boolean);
const extras = (c) => (c.camera ? EXTRAS.filter((n) => n <= Number(c.cameras)) : []);

// What stops the profile (field -> why) and what is worth knowing about it.
export function check(c) {
  const errors = {}, advice = [];
  const topic = (field) => { if (!TOPIC.test(c[field].trim())) errors[field] = "Not a topic's name, like /points"; };
  if (!FRAME.test(c.base.trim())) errors.base = "Not a frame's name, like base_link";
  if (c.lidar) {
    topic("scan");
    if (!(number(c.near) >= 0)) errors.near = "A number of metres";
    if (!(number(c.far) > (number(c.near) || 0))) errors.far = "A number of metres, more than the nearest";
  }
  if (c.lidar === "3d") {
    const all = [c.scan.trim(), ...list(c.scans)];
    if (!list(c.scans).every((t) => TOPIC.test(t))) errors.scans = "Topics' names, like /rear/points, with a comma between them";
    else if (new Set(all).size < all.length) errors.scans = "The same topic twice";
  }
  if (c.camera) {
    ["rgb", "depth", "info"].forEach(topic);
    const seen = new Set([c.depth.trim()]);
    for (const n of extras(c)) {
      ["rgb", "depth", "info"].forEach((t) => topic(t + n));
      const depth = c[`depth${n}`].trim();
      if (seen.has(depth)) errors[`depth${n}`] = "Another camera's topic";
      seen.add(depth);
    }
  }
  if (!c.lidar && !c.camera) errors.lidar = "It needs a LiDAR or a camera";
  if (c.lidar === "2d" && c.platform !== "ground") errors.lidar = "A 2D laser is only for a robot on wheels";
  if (c.place === "planar" && c.platform !== "ground") errors.place = "A flat floor is only for a robot on wheels";
  if (c.imu) topic("imuTopic");
  if (c.baro) topic("baroTopic");
  if (c.odom) topic("odomTopic");
  if (c.gnss) topic("gnssTopic");
  if (c.place === "floors" && String(c.height).trim() && !(number(c.height) > 0)) errors.height = "A number of metres, or empty";

  if (c.place === "floors" && !c.imu && !c.baro) advice.push("Without an IMU or a barometer an elevator ride cannot be measured.");
  else if (c.place === "floors" && !c.baro && c.platform === "handheld" && c.lidar) advice.push("To climb stairs with a LiDAR in the hand, a barometer helps.");
  if (c.place === "floors" && c.lidar === "2d" && !c.baro) advice.push("A 2D laser sees one level: only a barometer can tell it that the floor changed.");
  if (c.platform === "aerial" && !c.imu) advice.push("A drone without an IMU has no reliable attitude.");
  if (c.camera && !c.lidar && c.platform === "ground" && !c.odom) advice.push("With a camera alone, the wheel odometry helps where there is little to see.");
  if (extras(c).length || (c.lidar === "3d" && list(c.scans).length)) {
    advice.push("Each camera and each LiDAR needs its place on the robot in TF, well calibrated, and all of them the same clock.");
  }
  if (c.gnss) advice.push("The GPS places the map on the Earth and corrects its drift outdoors. If the receiver publishes its covariance, that is how much each fix counts.");
  return {errors, advice};
}

const RESERVED = /^(true|false|yes|no|on|off|null|y|n|~|[\d.].*)$/i;
const text = (s) => (RESERVED.test(s.trim()) ? JSON.stringify(s.trim()) : s.trim());

export function profile(c) {
  const out = ["strataslam:", "  version: 1", "", "robot:", `  platform: ${c.platform}`, `  base_frame: ${text(c.base)}`, "", "sensors:"];
  const add = (...lines) => out.push(...lines);
  if (c.lidar) {
    add("  lidar:", `    topic: ${text(c.scan)}`, ...(c.lidar === "2d" ? ["    type: 2d"] : []),
      "    # m: far enough to leave the robot's body out",
      `    min_range: ${number(c.near)}`, `    max_range: ${number(c.far)}`);
    if (c.lidar === "3d" && list(c.scans).length) add("    # more LiDARs, joined to the first", "    extra_topics:", ...list(c.scans).map((t) => `      - ${text(t)}`));
    if (c.along && c.lidar === "3d") add("    # what goes along with the robot does not hold its odometry back; more CPU", "    drop_moving: true");
  }
  if (c.camera) {
    const camera = CAMERAS[c.camera];
    add("  camera:", `    rgb_topic: ${text(c.rgb)}`, "    # aligned to the colour image", `    depth_topic: ${text(c.depth)}`,
      `    info_topic: ${text(c.info)}`, "    # m: where the camera is accurate", `    depth_min: ${camera.near}`, `    depth_max: ${camera.far}`);
    if (extras(c).length) add("    # they work with the first one", "    extra_cameras:");
    for (const n of extras(c)) {
      add(`      - rgb_topic: ${text(c[`rgb${n}`])}`, `        depth_topic: ${text(c[`depth${n}`])}`, `        info_topic: ${text(c[`info${n}`])}`);
    }
  }
  if (c.imu) {
    add("  imu:", `    topic: ${text(c.imuTopic)}`);
    const camera = CAMERAS[c.camera];
    if (camera && camera.noise && c.imuTopic.trim() === camera.imu) {
      add("    # from its datasheet", "    noise:", ...Object.entries(camera.noise).map(([k, v]) => `      ${k}: ${v}`));
    }
  }
  if (c.baro) add("  barometer:", `    topic: ${text(c.baroTopic)}`);
  if (c.odom) {
    add("  external_odometry:", `    topic: ${text(c.odomTopic)}`);
    if (c.lidar) add("    # the LiDAR uses it too", "    prior: true");
  }
  if (c.gnss) add("  gnss:", `    topic: ${text(c.gnssTopic)}`);
  if (c.camera) add("", "fusion:", "  # without it the camera does not recognise places", "  vocabulary: default", "  colorize_cloud: true");
  add("", "multifloor:", `  mode: ${c.place}`);
  if (c.place === "floors") {
    const height = String(c.height).trim();
    add("  # m between floors; null: not known", `  floor_height_prior: ${height ? number(height) : "null"}`);
  }
  add("", "output:", '  map_dir: "~/strataslam_maps/{date}_{time}"');
  if (c.fine) add("  # m between the points of the saved clouds", "  voxel_size: 0.02");
  if (c.place === "floors") add("  # puts the floors together at the end", "  fuse_on_save: true");
  return out.map((line) => line.replace(/# .*/, say)).join("\n") + "\n";
}

// ---- The form ----

function mount(root) {
  const c = {...START}, fields = {};
  const make = (tag, attributes = {}, ...children) => {
    const e = document.createElement(tag);
    for (const [k, v] of Object.entries(attributes)) (k in e ? (e[k] = v) : e.setAttribute(k, v));
    e.append(...children);
    return e;
  };
  const field = (name, label, input, shown = () => true) => {
    input.id = `pb-${name}`;
    const error = make("small", {className: "error", id: `pb-${name}-error`}), row = make("div", {className: "field"}, make("label", {htmlFor: input.id}, say(label)), input, error);
    input.setAttribute("aria-describedby", error.id);
    input.addEventListener("input", () => { c[name] = input.type === "checkbox" ? input.checked : input.value; changed(name); });
    fields[name] = {row, input, error, shown};
    return row;
  };
  const write = (name, label, shown) => field(name, label, make("input", {type: "text", spellcheck: false, autocomplete: "off", autocapitalize: "off"}), shown);
  const pick = (name, label, options, shown) => field(name, label, make("select", {}, ...options.map(([value, t]) => make("option", {value}, say(t)))), shown);
  const tick = (name, label, shown) => { const row = field(name, label, make("input", {type: "checkbox"}), shown); row.classList.add("tick"); return row; };
  const group = (title, ...rows) => make("fieldset", {}, make("legend", {}, say(title)), ...rows);

  const form = make("form", {},
    group("The robot",
      pick("platform", "What carries the sensors", [["ground", "A robot on wheels or legs"], ["handheld", "A person"], ["aerial", "A drone"]]),
      write("base", "Its frame (TF)")),
    group("The place",
      pick("place", "What it is like", [["floors", "Several floors"], ["planar", "One flat floor"], ["single", "One level with slopes, or outdoors"]]),
      write("height", "Metres from one floor to the next, if you know them", () => c.place === "floors")),
    group("LiDAR",
      pick("lidar", "Which one", [["3d", "3D LiDAR"], ["2d", "2D laser scanner"], ["", "None"]]),
      write("scan", "Its topic", () => c.lidar), write("near", "Nearest point (m)", () => c.lidar), write("far", "Farthest point (m)", () => c.lidar),
      write("scans", "More 3D LiDARs, if any: their topics, with a comma between them", () => c.lidar === "3d"),
      tick("along", "Traffic around it, or a group of people walking beside it (more CPU)", () => c.lidar === "3d")),
    group("RGB-D camera",
      pick("camera", "Which one", [["", "None"], ...Object.entries(CAMERAS).map(([k, v]) => [k, v.label])]),
      write("rgb", "Colour image", () => c.camera), write("depth", "Depth aligned to it", () => c.camera), write("info", "Its camera_info", () => c.camera),
      pick("cameras", "How many cameras", ["1", "2", "3", "4"].map((n) => [n, n]), () => c.camera),
      ...EXTRAS.flatMap((n) => [["rgb", "colour image"], ["depth", "depth aligned to it"], ["info", "camera_info"]]
        .map(([t, label]) => write(t + n, `${say("Camera")} ${n}: ${say(label)}`, () => extras(c).includes(n))))),
    group("Other sensors",
      tick("imu", "IMU"), write("imuTopic", "Its topic", () => c.imu), tick("baro", "Barometer"), write("baroTopic", "Its topic", () => c.baro),
      tick("odom", "Wheel odometry, or another one"), write("odomTopic", "Its topic", () => c.odom), tick("gnss", "GPS"), write("gnssTopic", "Its topic", () => c.gnss)),
    group("The map", tick("fine", "Finer clouds: a point every 2 cm, not every 5 (larger files)")));
  form.addEventListener("submit", (event) => event.preventDefault());

  const code = make("code"), notes = make("ul", {className: "notes"});
  const button = (label) => make("button", {type: "button", className: "md-button"}, say(label));
  const copy = button("Copy"), save = button("Download"), status = make("span", {role: "status"});
  copy.addEventListener("click", async () => {
    try { await navigator.clipboard.writeText(profile(c)); status.textContent = say("Copied"); } catch { status.textContent = say("Select the text and copy it"); }
  });
  save.addEventListener("click", () => {
    const url = URL.createObjectURL(new Blob([profile(c)], {type: "application/yaml"}));
    make("a", {href: url, download: "my_robot.yaml"}).click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  });

  // The options that follow from another, as long as they were not written by hand.
  const follow = (name, before, after) => { if (c[name] === before) c[name] = after; };
  let last = {...c};
  function changed(name) {
    if (name === "camera") {
      const a = CAMERAS[last.camera] || CAMERAS.realsense, b = CAMERAS[c.camera] || a;
      for (const t of ["rgb", "depth", "info"]) follow(t, a[t], b[t]);
      for (const n of EXTRAS) for (const [t, topic] of Object.entries(nth(b, n))) follow(t, nth(a, n)[t], topic);
    }
    if (name === "platform") {
      c.odom = c.platform === "ground";
      if (c.platform !== "ground") {
        if (c.lidar === "2d") { c.lidar = ""; c.camera ||= "realsense"; }
        if (c.place === "planar") c.place = "single";
      }
    }
    if (name === "lidar") {
      const two = c.lidar === "2d";
      follow("scan", two ? "/points" : "/scan", two ? "/scan" : "/points");
      follow("near", two ? "0.5" : "0.1", two ? "0.1" : "0.5");
      follow("far", two ? "50" : "10", two ? "10" : "50");
      if (two && c.place === "floors" && !c.baro) c.place = "planar";
    }
    // A camera in the hand is the robot, and its IMU the robot's.
    const own = (c.platform === "handheld" && !c.lidar && CAMERAS[c.camera]) || {}, all = Object.values(CAMERAS);
    if (name !== "base" && ["base_link", ...all.map((k) => k.frame)].includes(c.base)) c.base = own.frame || "base_link";
    if (name !== "imuTopic" && ["/imu", ...all.map((k) => k.imu)].includes(c.imuTopic)) c.imuTopic = own.imu || "/imu";
    last = {...c};
    draw();
  }
  function draw() {
    const {errors, advice} = check(c), bad = Object.keys(errors).length > 0;
    for (const [name, f] of Object.entries(fields)) {
      f.row.hidden = !f.shown();
      if (f.input.type === "checkbox") f.input.checked = c[name]; else if (f.input.value !== c[name]) f.input.value = c[name];
      f.error.textContent = say(errors[name] || "");
      f.input.setAttribute("aria-invalid", String(Boolean(errors[name])));
    }
    for (const o of fields.lidar.input.options) o.disabled = o.value === "2d" && c.platform !== "ground";
    for (const o of fields.place.input.options) o.disabled = o.value === "planar" && c.platform !== "ground";
    code.textContent = bad ? say("# Correct what is marked in red") : profile(c);
    copy.disabled = save.disabled = bad;
    status.textContent = "";
    notes.replaceChildren(...advice.map((a) => make("li", {}, say(a))));
    notes.hidden = !advice.length;
  }
  root.replaceChildren(form, make("div", {className: "result"}, make("div", {className: "actions"}, copy, save, status), make("pre", {}, code), notes));
  draw();
}

if (typeof document !== "undefined") {
  const root = document.getElementById("profile-builder");
  if (root) mount(root);
}
