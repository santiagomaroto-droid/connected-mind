/**
 * ConnectedMind v3.0 — Zero-Dependency Real-Time 3D Digital Twin Renderer.
 * Renders extruded industrial walls, rising 3D zone steel framing, articulated bipedal humanoids,
 * lifted rigid-body steel beams with live load/wrench tags, 3D parabolic CBBA mesh radio arcs,
 * and split-brain partition curtains at 60 FPS for 20-500+ robots.
 */

export class DigitalTwin3D {
  constructor() {
    this.yaw = -0.58;
    this.pitch = 0.64;
    this.zoom = 1.04;
    this.centerX = 600;
    this.centerY = 400;
    this.focal = 980;
    this.camDist = 1120;
    this.autoOrbit = false;
    this._projectedRobots = [];
  }

  resetCamera() {
    this.yaw = -0.58;
    this.pitch = 0.64;
    this.zoom = 1.04;
  }

  orbit(dx, dy) {
    this.yaw += dx * 0.0065;
    this.pitch = Math.max(0.26, Math.min(1.38, this.pitch + dy * 0.0055));
  }

  adjustZoom(deltaY) {
    const factor = deltaY > 0 ? 0.92 : 1.08;
    this.zoom = Math.max(0.55, Math.min(2.4, this.zoom * factor));
  }

  project(wx, wy, wz, viewW, viewH) {
    const x0 = wx - this.centerX;
    const y0 = wy - this.centerY;
    const z0 = wz;

    const cy = Math.cos(this.yaw);
    const sy = Math.sin(this.yaw);
    const cp = Math.cos(this.pitch);
    const sp = Math.sin(this.pitch);

    const rx = x0 * cy - y0 * sy;
    const ry = x0 * sy + y0 * cy;

    const camY = ry * sp - z0 * cp;
    const camZ = ry * cp + z0 * sp + this.camDist;

    const depth = Math.max(80, camZ);
    const baseScale = Math.min(viewW, viewH) / 860;
    const persp = (this.focal * this.zoom * baseScale) / depth;

    return {
      sx: viewW * 0.5 + rx * persp,
      sy: viewH * 0.52 + camY * persp,
      scale: persp,
      depth,
    };
  }

  screenToFloor(sx, sy, viewW, viewH) {
    let wx = this.centerX;
    let wy = this.centerY;
    for (let i = 0; i < 6; i++) {
      const p = this.project(wx, wy, 0, viewW, viewH);
      const ex = sx - p.sx;
      const ey = sy - p.sy;
      if (Math.hypot(ex, ey) < 0.8) break;
      const px = this.project(wx + 2, wy, 0, viewW, viewH);
      const py = this.project(wx, wy + 2, 0, viewW, viewH);
      const j00 = (px.sx - p.sx) / 2;
      const j01 = (py.sx - p.sx) / 2;
      const j10 = (px.sy - p.sy) / 2;
      const j11 = (py.sy - p.sy) / 2;
      const det = j00 * j11 - j01 * j10;
      if (Math.abs(det) < 1e-6) break;
      wx += (ex * j11 - ey * j01) / det;
      wy += (j00 * ey - j10 * ex) / det;
    }
    return { x: wx, y: wy };
  }

  pickRobot(sx, sy) {
    let bestId = null;
    let bestDist = 20;
    for (const item of this._projectedRobots) {
      const d = Math.hypot(item.sx - sx, item.sy - sy);
      if (d < bestDist) {
        bestDist = d;
        bestId = item.id;
      }
    }
    return bestId;
  }

  drawPoly(ctx, pts, fill, stroke, lineWidth = 1) {
    if (pts.length < 3) return;
    ctx.beginPath();
    ctx.moveTo(pts[0].sx, pts[0].sy);
    for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i].sx, pts[i].sy);
    ctx.closePath();
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    if (stroke) {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = lineWidth;
      ctx.stroke();
    }
  }

  drawBox3D(ctx, x, y, w, h, z0, z1, viewW, viewH, colors) {
    const b0 = this.project(x, y, z0, viewW, viewH);
    const b1 = this.project(x + w, y, z0, viewW, viewH);
    const b2 = this.project(x + w, y + h, z0, viewW, viewH);
    const b3 = this.project(x, y + h, z0, viewW, viewH);

    const t0 = this.project(x, y, z1, viewW, viewH);
    const t1 = this.project(x + w, y, z1, viewW, viewH);
    const t2 = this.project(x + w, y + h, z1, viewW, viewH);
    const t3 = this.project(x, y + h, z1, viewW, viewH);

    const faces = [
      { pts: [b0, b1, t1, t0], depth: (b0.depth + b1.depth) * 0.5, fill: colors.sideA },
      { pts: [b1, b2, t2, t1], depth: (b1.depth + b2.depth) * 0.5, fill: colors.sideB },
      { pts: [b2, b3, t3, t2], depth: (b2.depth + b3.depth) * 0.5, fill: colors.sideA },
      { pts: [b3, b0, t0, t3], depth: (b3.depth + b0.depth) * 0.5, fill: colors.sideB },
    ];
    faces.sort((a, b) => b.depth - a.depth);
    for (const f of faces) this.drawPoly(ctx, f.pts, f.fill, colors.stroke, 0.9);
    this.drawPoly(ctx, [t0, t1, t2, t3], colors.top, colors.stroke, 1.1);
  }

  render(ctx, viewW, viewH, frame, opts) {
    const { statusMeta, selectedRobotId, showPaths, showDagLines, perceptionWaves, labels } = opts;
    const nowSec = performance.now() / 1000;

    if (this.autoOrbit) {
      this.yaw += 0.0028;
    }

    const bgGrad = ctx.createRadialGradient(
      viewW * 0.5,
      viewH * 0.35,
      30,
      viewW * 0.5,
      viewH * 0.5,
      Math.max(viewW, viewH) * 0.8
    );
    bgGrad.addColorStop(0, "#0e172a");
    bgGrad.addColorStop(1, "#050811");
    ctx.fillStyle = bgGrad;
    ctx.fillRect(0, 0, viewW, viewH);

    if (!frame) return;

    const W = frame.arena.width;
    const H = frame.arena.height;

    // 1. 3D Floor Slab
    this.drawBox3D(ctx, 0, 0, W, H, -16, 0, viewW, viewH, {
      top: "#0a1120",
      sideA: "#0f172a",
      sideB: "#172033",
      stroke: "#1e3a5f",
    });

    ctx.save();
    ctx.strokeStyle = "rgba(56, 189, 248, 0.08)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = 0; x <= W; x += 60) {
      const p0 = this.project(x, 0, 0.5, viewW, viewH);
      const p1 = this.project(x, H, 0.5, viewW, viewH);
      ctx.moveTo(p0.sx, p0.sy);
      ctx.lineTo(p1.sx, p1.sy);
    }
    for (let y = 0; y <= H; y += 60) {
      const p0 = this.project(0, y, 0.5, viewW, viewH);
      const p1 = this.project(W, y, 0.5, viewW, viewH);
      ctx.moveTo(p0.sx, p0.sy);
      ctx.lineTo(p1.sx, p1.sy);
    }
    ctx.stroke();
    ctx.restore();

    // 2. Zones + Rising 3D Steel Framing
    for (const z of frame.zones) {
      const f0 = this.project(z.x, z.y, 1, viewW, viewH);
      const f1 = this.project(z.x + z.width, z.y, 1, viewW, viewH);
      const f2 = this.project(z.x + z.width, z.y + z.height, 1, viewW, viewH);
      const f3 = this.project(z.x, z.y + z.height, 1, viewW, viewH);
      this.drawPoly(ctx, [f0, f1, f2, f3], `${z.color}18`, `${z.color}88`, 1.4);

      if (z.progress > 0.02) {
        const frameH = 12 + z.progress * 58;
        const c0 = this.project(z.x + 4, z.y + 4, frameH, viewW, viewH);
        const c1 = this.project(z.x + z.width - 4, z.y + 4, frameH, viewW, viewH);
        const c2 = this.project(z.x + z.width - 4, z.y + z.height - 4, frameH, viewW, viewH);
        const c3 = this.project(z.x + 4, z.y + z.height - 4, frameH, viewW, viewH);
        ctx.save();
        ctx.strokeStyle = `${z.color}aa`;
        ctx.lineWidth = 1.6;
        const bases = [f0, f1, f2, f3];
        const tops = [c0, c1, c2, c3];
        for (let i = 0; i < 4; i++) {
          ctx.beginPath();
          ctx.moveTo(bases[i].sx, bases[i].sy);
          ctx.lineTo(tops[i].sx, tops[i].sy);
          ctx.stroke();
        }
        this.drawPoly(ctx, tops, `${z.color}0f`, `${z.color}cc`, 1.5);
        ctx.restore();
      }

      const lbl = this.project(z.x + z.width * 0.5, z.y + 16, 6, viewW, viewH);
      ctx.save();
      ctx.fillStyle = "#e2e8f0";
      ctx.font = `600 ${Math.max(9, Math.min(12, 11 * lbl.scale))}px Inter, sans-serif`;
      ctx.textAlign = "center";
      ctx.fillText(`${z.name} (${Math.round(z.progress * 100)}%)`, lbl.sx, lbl.sy);
      ctx.restore();
    }

    // 3. MAPF Floor Paths
    if (showPaths && frame.sample_paths) {
      ctx.save();
      ctx.strokeStyle = "rgba(56, 189, 248, 0.34)";
      ctx.lineWidth = 1.3;
      ctx.setLineDash([4, 4]);
      for (const path of frame.sample_paths) {
        if (path.length < 2) continue;
        ctx.beginPath();
        const p0 = this.project(path[0][0], path[0][1], 2, viewW, viewH);
        ctx.moveTo(p0.sx, p0.sy);
        for (let i = 1; i < path.length; i++) {
          const pi = this.project(path[i][0], path[i][1], 2, viewW, viewH);
          ctx.lineTo(pi.sx, pi.sy);
        }
        ctx.stroke();
      }
      ctx.restore();
    }

    // 4. Obstacles & Perception Waves
    for (const obs of frame.obstacles || []) {
      const center = this.project(obs.x, obs.y, 2, viewW, viewH);
      const edge = this.project(obs.x + obs.radius, obs.y, 2, viewW, viewH);
      const sr = Math.max(8, Math.hypot(edge.sx - center.sx, edge.sy - center.sy));
      ctx.save();
      ctx.beginPath();
      ctx.ellipse(center.sx, center.sy, sr, sr * Math.sin(this.pitch), 0, 0, Math.PI * 2);
      ctx.fillStyle = obs.discovered ? "rgba(244, 63, 94, 0.28)" : "rgba(245, 158, 11, 0.16)";
      ctx.strokeStyle = obs.discovered ? "#f43f5e" : "#f59e0b";
      ctx.lineWidth = 2;
      ctx.fill();
      ctx.stroke();
      const top = this.project(obs.x, obs.y, 32, viewW, viewH);
      ctx.beginPath();
      ctx.moveTo(center.sx, center.sy);
      ctx.lineTo(top.sx, top.sy);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(top.sx, top.sy, 4.5, 0, Math.PI * 2);
      ctx.fillStyle = obs.discovered ? "#fb7185" : "#fbbf24";
      ctx.fill();
      ctx.restore();
    }

    for (let i = perceptionWaves.length - 1; i >= 0; i--) {
      const w = perceptionWaves[i];
      w.r += 10.0;
      w.alpha *= 0.94;
      const c = this.project(w.x, w.y, 3, viewW, viewH);
      const e = this.project(w.x + w.r, w.y, 3, viewW, viewH);
      const sr = Math.hypot(e.sx - c.sx, e.sy - c.sy);
      ctx.save();
      ctx.beginPath();
      ctx.ellipse(c.sx, c.sy, sr, sr * Math.sin(this.pitch), 0, 0, Math.PI * 2);
      ctx.strokeStyle = `rgba(34, 211, 238, ${w.alpha})`;
      ctx.lineWidth = 2.2;
      ctx.stroke();
      ctx.restore();
      if (w.alpha < 0.03) perceptionWaves.splice(i, 1);
    }

    // 5. Depth-sorted 3D Solids
    const renderQueue = [];
    this._projectedRobots = [];
    const fleetSize = frame.robots.length;
    const detailedHumanoid = fleetSize <= 220;

    for (const w of frame.walls || []) {
      const p = this.project(w.x + w.width * 0.5, w.y + w.height * 0.5, 22, viewW, viewH);
      renderQueue.push({
        depth: p.depth,
        draw: () => {
          this.drawBox3D(ctx, w.x, w.y, w.width, w.height, 0, 44, viewW, viewH, {
            top: "#334155",
            sideA: "#1e293b",
            sideB: "#0f172a",
            stroke: "#475569",
          });
        },
      });
    }

    for (const bay of frame.charging_bays || []) {
      const base = this.project(bay.x, bay.y, 0, viewW, viewH);
      renderQueue.push({
        depth: base.depth,
        draw: () => {
          this.drawBox3D(ctx, bay.x - 14, bay.y - 14, 28, 28, 0, 26, viewW, viewH, {
            top: "rgba(168, 85, 247, 0.72)",
            sideA: "rgba(126, 34, 206, 0.55)",
            sideB: "rgba(88, 28, 135, 0.65)",
            stroke: "#c084fc",
          });
        },
      });
    }

    // Floating force-sharing tags for actively carried rigid payloads
    const activeRigidTags = [];

    for (const pl of frame.payloads || []) {
      const isHeavy = pl.mass_kg >= 80;
      const isCarried = pl.carrier_ids && pl.carrier_ids.length > 0;
      if (!isHeavy && pl.installed) continue;

      const zBase = isCarried ? 16 : 1;
      const zTop = zBase + (isHeavy ? 10 : 9);
      const center = this.project(pl.x, pl.y, (zBase + zTop) * 0.5, viewW, viewH);

      if (isHeavy && isCarried && activeRigidTags.length < 4) {
        const tagPt = this.project(pl.x, pl.y, zTop + 16, viewW, viewH);
        activeRigidTags.push({
          sx: tagPt.sx,
          sy: tagPt.sy,
          text: `${pl.mass_kg.toFixed(0)}kg · ${pl.load_per_robot_kg.toFixed(0)}kg/bot · ${pl.internal_wrench_n.toFixed(0)}N`,
        });
      }

      renderQueue.push({
        depth: center.depth - (isCarried ? 8 : 0),
        draw: () => {
          const halfL = isHeavy ? (pl.length || 44) * 0.5 : 7;
          const halfW = isHeavy ? 6.5 : 7;
          const ch = Math.cos(pl.heading || 0);
          const sh = Math.sin(pl.heading || 0);
          const corners = [
            [-halfL, -halfW],
            [halfL, -halfW],
            [halfL, halfW],
            [-halfL, halfW],
          ].map(([lx, ly]) => [pl.x + lx * ch - ly * sh, pl.y + lx * sh + ly * ch]);

          const bot = corners.map(([cx, cy]) => this.project(cx, cy, zBase, viewW, viewH));
          const top = corners.map(([cx, cy]) => this.project(cx, cy, zTop, viewW, viewH));

          const topFill = pl.installed
            ? "#10b981"
            : isHeavy
            ? isCarried
              ? "#fbbf24"
              : "#d97706"
            : "#38bdf8";
          const sideFill = pl.installed ? "#047857" : isHeavy ? "#92400e" : "#0369a1";
          const strokeCol = isCarried ? "#fef08a" : "#e2e8f0";

          for (let i = 0; i < 4; i++) {
            const ni = (i + 1) % 4;
            this.drawPoly(ctx, [bot[i], bot[ni], top[ni], top[i]], sideFill, strokeCol, 0.8);
          }
          this.drawPoly(ctx, top, topFill, strokeCol, isCarried ? 1.5 : 1.0);
        },
      });
    }

    const robotScreenMap = new Map();
    for (const rb of frame.robots) {
      const [id, x, y, statusCode, , , heading] = rb;
      const meta = statusMeta[statusCode] || statusMeta[0];
      const foot = this.project(x, y, 0, viewW, viewH);
      const torso = this.project(x, y, 13, viewW, viewH);
      const head = this.project(x, y, 22, viewW, viewH);
      robotScreenMap.set(id, { foot, torso, head, x, y });
      this._projectedRobots.push({ id, sx: torso.sx, sy: torso.sy });

      const isSelected = id === selectedRobotId;
      const s = Math.max(0.42, foot.scale);

      renderQueue.push({
        depth: foot.depth,
        draw: () => {
          ctx.save();
          ctx.beginPath();
          ctx.ellipse(foot.sx, foot.sy, (isSelected ? 10 : 5.8) * s, (isSelected ? 5.5 : 3.2) * s, 0, 0, Math.PI * 2);
          ctx.fillStyle = isSelected ? "rgba(255,255,255,0.45)" : `${meta.color}40`;
          ctx.fill();
          if (isSelected || statusCode === 3 || statusCode === 7 || statusCode === 6) {
            ctx.strokeStyle = isSelected ? "#ffffff" : meta.color;
            ctx.lineWidth = isSelected ? 2 : 1.1;
            ctx.stroke();
          }

          if (detailedHumanoid) {
            const walk = (statusCode === 1 || statusCode === 7) ? Math.sin(nowSec * 12 + x * 0.2) * 2.5 * s : 0;
            ctx.strokeStyle = "#cbd5e1";
            ctx.lineWidth = Math.max(1.2, 2.0 * s);
            ctx.beginPath();
            ctx.moveTo(torso.sx - 1.8 * s, torso.sy + 2 * s);
            ctx.lineTo(foot.sx - 2.2 * s + walk, foot.sy);
            ctx.moveTo(torso.sx + 1.8 * s, torso.sy + 2 * s);
            ctx.lineTo(foot.sx + 2.2 * s - walk, foot.sy);
            ctx.stroke();

            ctx.fillStyle = meta.color;
            ctx.beginPath();
            ctx.roundRect(torso.sx - 3.6 * s, torso.sy - 5.2 * s, 7.2 * s, 9.2 * s, 2 * s);
            ctx.fill();

            if (statusCode === 7 || statusCode === 3) {
              const reach = this.project(x + Math.cos(heading) * 10, y + Math.sin(heading) * 10, 17, viewW, viewH);
              ctx.strokeStyle = "#f8fafc";
              ctx.lineWidth = Math.max(1.2, 1.8 * s);
              ctx.beginPath();
              ctx.moveTo(torso.sx - 3 * s, torso.sy - 3 * s);
              ctx.lineTo(reach.sx, reach.sy);
              ctx.moveTo(torso.sx + 3 * s, torso.sy - 3 * s);
              ctx.lineTo(reach.sx, reach.sy);
              ctx.stroke();
            }

            ctx.beginPath();
            ctx.arc(head.sx, head.sy, Math.max(2.2, 3.3 * s), 0, Math.PI * 2);
            ctx.fillStyle = "#f1f5f9";
            ctx.fill();
            ctx.beginPath();
            ctx.arc(head.sx + Math.cos(heading) * 1.4 * s, head.sy, Math.max(1.1, 1.5 * s), 0, Math.PI * 2);
            ctx.fillStyle = statusCode === 6 ? "#f43f5e" : "#22d3ee";
            ctx.fill();
          } else {
            ctx.strokeStyle = meta.color;
            ctx.lineWidth = Math.max(2.2, 4.0 * s);
            ctx.lineCap = "round";
            ctx.beginPath();
            ctx.moveTo(foot.sx, foot.sy);
            ctx.lineTo(head.sx, head.sy);
            ctx.stroke();
            ctx.beginPath();
            ctx.arc(head.sx, head.sy, Math.max(1.8, 2.4 * s), 0, Math.PI * 2);
            ctx.fillStyle = "#f8fafc";
            ctx.fill();
          }
          ctx.restore();
        },
      });
    }

    renderQueue.sort((a, b) => b.depth - a.depth);
    for (const item of renderQueue) item.draw();

    // 6. Elevated 3D Squad Force Beams
    if (showDagLines) {
      for (const sq of frame.squads || []) {
        const isTransport = sq.stage === "RIGID_TRANSPORT";
        const pulse = 0.55 + 0.45 * Math.sin(nowSec * 6.5);
        const center3D = this.project(sq.center_x, sq.center_y, isTransport ? 20 : 12, viewW, viewH);
        ctx.save();
        ctx.strokeStyle = isTransport
          ? `rgba(251, 191, 36, ${0.65 + pulse * 0.35})`
          : sq.synchronized
          ? `rgba(34, 211, 238, ${0.55 + pulse * 0.4})`
          : "rgba(249, 115, 22, 0.45)";
        ctx.lineWidth = isTransport ? 2.2 : 1.6;
        if (!sq.synchronized && !isTransport) ctx.setLineDash([4, 4]);
        for (const rid of sq.member_ids) {
          const rs = robotScreenMap.get(rid);
          if (!rs) continue;
          ctx.beginPath();
          ctx.moveTo(center3D.sx, center3D.sy);
          ctx.lineTo(rs.torso.sx, rs.torso.sy);
          ctx.stroke();
        }
        ctx.restore();
      }
    }

    // 7. Crisp 3D Parabolic Purple CBBA Mesh Radio Arcs
    if (showDagLines && frame.mesh_links && frame.mesh_links.length > 0) {
      const alpha = 0.52 + 0.28 * Math.sin(nowSec * 5.0);
      ctx.save();
      ctx.strokeStyle = `rgba(192, 132, 252, ${alpha})`;
      ctx.lineWidth = 1.6;
      for (const seg of frame.mesh_links) {
        const p0 = this.project(seg[0], seg[1], 19, viewW, viewH);
        const p1 = this.project(seg[2], seg[3], 19, viewW, viewH);
        const mid = this.project((seg[0] + seg[2]) * 0.5, (seg[1] + seg[3]) * 0.5, 58, viewW, viewH);
        ctx.beginPath();
        ctx.moveTo(p0.sx, p0.sy);
        ctx.quadraticCurveTo(mid.sx, mid.sy, p1.sx, p1.sy);
        ctx.stroke();
      }
      ctx.restore();
    }

    // 8. 3D Split-Brain RF Partition Curtain
    if (frame.metrics.network && frame.metrics.network.partition_active) {
      const px = frame.metrics.network.partition_x || 600;
      const b0 = this.project(px, 0, 0, viewW, viewH);
      const b1 = this.project(px, H, 0, viewW, viewH);
      const t1 = this.project(px, H, 88, viewW, viewH);
      const t0 = this.project(px, 0, 88, viewW, viewH);
      const flicker = 0.22 + 0.08 * Math.sin(nowSec * 9.0);
      this.drawPoly(ctx, [b0, b1, t1, t0], `rgba(244, 63, 94, ${flicker})`, "#fb7185", 2.0);
      const lbl = this.project(px, H * 0.5, 96, viewW, viewH);
      ctx.save();
      ctx.fillStyle = "#fecdd3";
      ctx.font = "700 11px Consolas, monospace";
      ctx.textAlign = "center";
      ctx.fillText(labels.partCurtain, lbl.sx, lbl.sy);
      ctx.restore();
    }

    // 9. Floating Force-Sharing Telemetry Pills above Active Rigid Transports
    for (const tag of activeRigidTags) {
      ctx.save();
      ctx.font = "700 9.8px Consolas, monospace";
      const tw = ctx.measureText(tag.text).width + 10;
      ctx.fillStyle = "rgba(15, 23, 42, 0.86)";
      ctx.strokeStyle = "#fbbf24";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(tag.sx - tw * 0.5, tag.sy - 10, tw, 16, 4);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = "#fef08a";
      ctx.textAlign = "center";
      ctx.fillText(tag.text, tag.sx, tag.sy + 1.5);
      ctx.restore();
    }

    // Bottom camera hint
    ctx.save();
    ctx.fillStyle = "rgba(148, 163, 184, 0.72)";
    ctx.font = "600 10.5px Inter, sans-serif";
    ctx.fillText(labels.camHint, 14, viewH - 12);
    ctx.restore();
  }
}
