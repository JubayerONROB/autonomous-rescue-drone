// yolo_detector: emulates YOLOv8n person detection on the down-looking camera.
// Calibrated loosely to the repo benchmark (P=0.72, R=0.65 @ ~5 FPS on a RPi 4B).
// Detection probability depends on the pixels on target, light (or thermal), rain,
// lens fog, motion blur and occlusion. Look-alike clutter produces false positives.
//
// survivor_tracker: centroid tracker in the map frame. Detections are geo-located with
// the *estimated* pose (so GPS error goes into the geo-tag). Tracks are confirmed after N hits.

import { gauss, mulberry32 } from '../sim/world.js';

const sigmoid = (x) => 1 / (1 + Math.exp(-x));

export function detectionModel(t, img, P) {
  const thermal = P['perception.thermal'];
  const sizeF = sigmoid((t.size_px - 7) / 2.2);
  const light = thermal ? 1 : Math.min(1, Math.max(0.04, img.light * 1.3));
  const rainF = 1 - (thermal ? 0.3 : 0.45) * img.rain;
  const fogF = 1 - 0.85 * img.lens_fog;
  const blurF = 1 / (1 + (img.blur_px / 4) ** 2);
  const occF = 1 - t.occlusion * (thermal ? 0.6 : 1);
  // Clutter looks less human the more pixels the network gets (it can tell at low altitude)
  const like = t.kind === 'person' ? (thermal ? 1 : 0.95) : t.likeness * (1 - sigmoid((t.size_px - 28) / 6)) * (thermal ? 0.4 : 1);
  return 0.95 * sizeF * light * rainF * fogF * blurF * occF * like;
}

export function createPerception(core, map) {
  const det = core.createNode('yolo_detector');
  const trk = core.createNode('survivor_tracker');
  const pubDet = det.createPublisher('/perception/detections', 'vision_msgs/msg/Detection2DArray');
  const pubQ = det.createPublisher('/perception/status', 'sim_msgs/msg/PerceptionStatus');
  const pubTracks = trk.createPublisher('/rescue/candidates', 'sim_msgs/msg/TrackArray');
  const rng = mulberry32(4242);
  let est = null, tracks = [], nextId = 1, lastQuality = 1;

  function reset() { est = null; tracks = []; nextId = 1; }

  det.createSubscription('/drone/odom_est', 'nav_msgs/msg/Odometry', (m) => { est = m; });

  det.createSubscription('/camera/image_meta', 'sim_msgs/msg/CameraFrame', (img) => {
    const P = core.params, thr = P['perception.conf_threshold'];
    const detections = [];
    for (const t of img.targets) {
      const mean = detectionModel(t, img, P);
      const conf = Math.max(0, Math.min(0.99, mean + gauss(rng) * 0.12));
      if (conf >= thr) {
        const s = t.size_px * 1.6;
        detections.push({ bbox: { cx: t.u + gauss(rng) * 1.5, cy: t.v + gauss(rng) * 1.5, w: s, h: s * 1.3 }, score: conf, cls: 'person', _gt: t.gt_id });
      }
    }
    // background false positives (random texture: waves, debris)
    const lambda = 0.05 * Math.exp(-(thr - 0.3) * 9) * (1 + img.rain + img.lens_fog);
    if (rng() < lambda) {
      detections.push({ bbox: { cx: rng() * img.width, cy: rng() * img.height, w: 14, h: 18 }, score: thr + rng() * 0.08, cls: 'person', _gt: -1 });
    }

    // Expected image quality for a nominal person at current altitude -> used by adaptive search
    const gsd = img.footprint[0] / img.width;
    const nominal = { size_px: 0.6 / gsd, occlusion: 0.15, kind: 'person', likeness: 1 };
    const pMean = detectionModel(nominal, img, P);
    // probability a single frame passes threshold
    const pFrame = 1 - normCdf((thr - pMean) / 0.12);
    lastQuality = pFrame;
    pubQ.publish({ header: core.header(), expected_recall: pFrame, mean_conf: pMean, pixels_on_target: nominal.size_px, lens_fog: img.lens_fog, blur_px: img.blur_px, light: img.light, rain: img.rain });

    // geo-locate using the ESTIMATED pose + the prior elevation map (DEM: roofs, dry land)
    if (est) {
      const k = (2 * Math.tan((P['perception.hfov'] * Math.PI) / 360)) / img.width;
      for (const d of detections) {
        let ground = 0.6, wx = 0, wy = 0;
        for (let it = 0; it < 3; it++) {
          const gsdE = Math.max(1, est.position[2] - ground) * k;
          wx = est.position[0] + (d.bbox.cx - img.width / 2) * gsdE;
          wy = est.position[1] - (d.bbox.cy - img.height / 2) * gsdE;
          ground = Math.max(0.6, map.surfaceHeight(wx, wy));
        }
        d.world = [wx, wy, ground];
      }
    }
    pubDet.publish({ header: core.header('camera'), detections, width: img.width, height: img.height });
  });

  trk.createSubscription('/perception/detections', 'vision_msgs/msg/Detection2DArray', (m) => {
    const t = trk.now(), P = core.params;
    for (const d of m.detections) {
      if (!d.world) continue;
      let best = null, bd = 7;
      for (const tr of tracks) {
        const dd = Math.hypot(tr.pos[0] - d.world[0], tr.pos[1] - d.world[1]);
        if (dd < bd) { bd = dd; best = tr; }
      }
      if (!best) {
        best = { id: nextId++, pos: d.world.slice(), hits: 0, maxScore: 0, first: t, last: t, confirmed: false, status: 'tentative', recent: [] };
        tracks.push(best);
      }
      const k = 1 / Math.min(best.hits + 1, 8);
      best.pos = best.pos.map((x, i) => x + (d.world[i] - x) * k);
      best.hits++; best.last = t; best.maxScore = Math.max(best.maxScore, d.score);
      best.recent.push({ t, s: d.score });
      best.recent = best.recent.filter((r) => t - r.t < 4);
      if (!best.confirmed && best.recent.length >= P['perception.confirm_hits']) {
        best.confirmed = true; best.status = 'candidate';
        trk.log('INFO', `Track #${best.id} confirmed after ${best.recent.length} hits (max conf ${best.maxScore.toFixed(2)})`);
      }
    }
  });

  trk.createSubscription('/rescue/track_status', 'sim_msgs/msg/TrackStatus', (m) => {
    const tr = tracks.find((x) => x.id === m.id);
    if (tr) tr.status = m.status;
  });

  trk.createTimer(0.5, () => {
    const t = trk.now();
    tracks = tracks.filter((tr) => tr.confirmed || t - tr.last < 6);
    pubTracks.publish({ header: core.header(), tracks: tracks.map((tr) => ({ ...tr, recent: tr.recent.length })) });
  });

  return {
    node: det, reset,
    tracks: () => tracks,
    setStatus(id, status) { const tr = tracks.find((x) => x.id === id); if (tr) tr.status = status; },
    quality: () => lastQuality,
  };
}

function normCdf(x) {
  // Abramowitz-Stegun approximation
  const t = 1 / (1 + 0.2316419 * Math.abs(x));
  const d = 0.3989423 * Math.exp((-x * x) / 2);
  const p = d * t * (0.3193815 + t * (-0.3565638 + t * (1.781478 + t * (-1.821256 + t * 1.330274))));
  return x > 0 ? 1 - p : p;
}
