#!/usr/bin/env node
// The page that writes profiles (docs/javascripts/profile_builder.mjs) against its samples, which the core's tests load
// (Profiles.WhatTheProfileBuilderWritesIsValid). With --write, it writes the samples again.
//
// Usage: node scripts/check_profile_builder.mjs [--write]
import {mkdirSync, readdirSync, readFileSync, rmSync, writeFileSync} from "node:fs";
import {fileURLToPath} from "node:url";
import {CAMERAS, START, check, nth, profile} from "../docs/javascripts/profile_builder.mjs";

const DIR = fileURLToPath(new URL("../strataslam_core/test/profile_builder/", import.meta.url));
const camera = (name) => ({camera: name, rgb: CAMERAS[name].rgb, depth: CAMERAS[name].depth, info: CAMERAS[name].info});
const scan = {lidar: "2d", scan: "/scan", near: "0.1", far: "10"};
const SAMPLES = {
  start: {},
  ground_all: {...camera("realsense"), baro: true, gnss: true, height: "3.9", fine: true},
  ground_camera: {...camera("realsense"), lidar: "", place: "planar", imu: false},
  ground_scan: {...scan, place: "planar", imu: false, odom: false},
  ground_scan_camera: {...scan, ...camera("other"), place: "planar", odom: false},
  ground_scan_floors: {...scan, baro: true},
  handheld_realsense: {platform: "handheld", base: "camera_link", lidar: "", ...camera("realsense"), imuTopic: "/camera/imu", odom: false},
  handheld_oak: {platform: "handheld", base: "oak_base_frame", lidar: "", ...camera("oak"), imuTopic: "/oak/imu", odom: false, height: "3,2"},
  handheld_lidar: {platform: "handheld", baro: true, odom: false},
  aerial_lidar: {platform: "aerial", odom: false, place: "single", gnss: true},
  car_in_traffic: {place: "single", along: true},
  several_cameras: {...camera("oak"), lidar: "", cameras: "4", ...nth(CAMERAS.oak, 2), ...nth(CAMERAS.oak, 3), ...nth(CAMERAS.oak, 4)},
  several_lidars_and_cameras: {...camera("realsense"), cameras: "2", scans: "/left/points, /right/points"},
  one_scanner_after_two_lidars: {...scan, place: "planar", scans: "/rear/points"},
  names_to_quote: {base: "yes", scan: "null", imuTopic: "on"},
};

let failed = 0;
const fail = (message) => { console.error(message); failed += 1; };
if (process.argv.includes("--write")) {
  rmSync(DIR, {recursive: true, force: true});
  mkdirSync(DIR, {recursive: true});
  for (const [name, c] of Object.entries(SAMPLES)) writeFileSync(`${DIR}${name}.yaml`, profile({...START, ...c}));
}
for (const [name, c] of Object.entries(SAMPLES)) {
  const all = {...START, ...c}, {errors} = check(all);
  if (Object.keys(errors).length) fail(`${name}: ${JSON.stringify(errors)}`);
  let sample = "";
  try { sample = readFileSync(`${DIR}${name}.yaml`, "utf8"); } catch { /* reported below */ }
  if (sample !== profile(all)) fail(`${name}.yaml is not what the page writes: run it with --write and look at the change`);
}
for (const file of readdirSync(DIR)) if (!(file.replace(/\.yaml$/, "") in SAMPLES)) fail(`${file} is no sample`);

// What the page has to refuse.
const REFUSED = {
  lidar: [{lidar: "", camera: ""}, {platform: "handheld", ...scan}], place: [{platform: "aerial", place: "planar"}],
  scan: [{scan: ""}, {scan: "/a b"}, {scan: "/points: x"}, {scan: "/2d"}], base: [{base: ""}, {base: "a b"}],
  near: [{near: "-1"}, {near: "x"}], far: [{far: "0.5"}, {far: ""}], scans: [{scans: "/points"}, {scans: "/a, /a"}, {scans: "/a b/2c"}],
  rgb2: [{...camera("realsense"), cameras: "2", rgb2: ""}],
  depth3: [{...camera("realsense"), cameras: "3", depth3: START.depth2}, {...camera("realsense"), cameras: "3", depth3: START.depth}],
  height: [{height: "0"}, {height: "tall"}],
};
for (const [field, cases] of Object.entries(REFUSED)) {
  for (const c of cases) if (!check({...START, ...c}).errors[field]) fail(`accepted: ${JSON.stringify(c)}`);
}
console.log(failed ? `${failed} failed` : `${Object.keys(SAMPLES).length} samples as the page writes them`);
process.exit(failed ? 1 : 0);
