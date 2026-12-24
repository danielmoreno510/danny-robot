"""Guarda los estados con que acaba la política de levantarse, justo cuando se hace el relevo a la marcha.

Cada robot empieza tumbado (boca abajo o arriba, aleatorización completa de la etapa 3) y la política de levantarse corre hasta que cumple «de pie»
(pelvis, tronco y dos pies durante 3 s con velocidad media baja, igual que `measure_getup.py`, salvo el contacto de otros eslabones). En ese
instante se guardan articulaciones, velocidades de articulación, altura de la raíz y orientación sin guiñada. La marcha se entrena empezando
en parte de esos estados (`DANNY_GETUP_END_STATES`), para que el relevo no la pille en una postura que no ha visto.

Uso (desde training/, sin variables DANNY_* de marcha):
    .venv/Scripts/python.exe scripts/export_getup_end_states.py --checkpoint policies/levantarse_b_model_5998.pt --output policies/estados_finales_levantarse_b.pt
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import torch
from mjlab.utils.lab_api.math import quat_from_euler_xyz, quat_mul

from danny_training import getup
from danny_training.evaluation import eval_env_cfg, load_policy

GETUP_TASK = "Mjlab-GetUp-Danny"
WINDOW_S, SPEED_MAX = 3.0, 0.05


def main() -> None:
  parser = argparse.ArgumentParser()
  parser.add_argument("--checkpoint", required=True, type=Path)
  parser.add_argument("--output", required=True, type=Path)
  parser.add_argument("--voltages", type=float, nargs="+", default=[6.0, 6.6, 7.4, 8.4])
  parser.add_argument("--num-envs", type=int, default=512)
  parser.add_argument("--seconds", type=float, default=20.0)
  args = parser.parse_args()

  names, pos, vel, zs, quats = None, [], [], [], []
  for vin in args.voltages:
    cfg = eval_env_cfg(args.num_envs, args.seconds + 1.0, vin, task=GETUP_TASK)
    cfg.events["reset_lying"].params["prone_fraction"] = 0.5
    env, policy = load_policy(cfg, args.checkpoint, task=GETUP_TASK)
    u = env.unwrapped
    robot = u.scene["robot"]
    n, dt = args.num_envs, u.step_dt
    pelvis_id = robot.find_sites(["pelvis"])[0][0]
    names = list(robot.joint_names)
    window = int(WINDOW_S / dt)
    run = torch.zeros(n, dtype=torch.int32, device=u.device)
    ring = torch.zeros(n, window, device=u.device)
    done = torch.zeros(n, dtype=torch.bool, device=u.device)
    saved = {k: torch.zeros(n, *s, device=u.device) for k, s in (("pos", (len(names),)), ("vel", (len(names),)), ("z", ()), ("quat", (4,)))}
    obs = env.get_observations()
    with torch.inference_mode():
      for step in range(int(args.seconds / dt)):
        obs, _, _, _ = env.step(policy(obs))
        z = robot.data.site_pos_w[:, pelvis_id, 2]
        tilt = torch.acos((-robot.data.projected_gravity_b[:, 2]).clamp(-1.0, 1.0))
        feet = (u.scene["feet_ground_contact"].data.found.reshape(n, -1)[:, :2] > 0).all(dim=1)
        run = (run + 1) * ((z >= getup.STOOD_PELVIS_M) & (tilt <= getup.STOOD_TILT_RAD) & feet).to(torch.int32)
        ring[:, step % window] = robot.data.root_com_lin_vel_b[:, :2].norm(dim=1)
        new = ~done & (run >= window) & (ring.mean(dim=1) <= SPEED_MAX)
        if new.any():
          q = robot.data.root_link_quat_w
          yaw = torch.atan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))
          zero = torch.zeros_like(yaw)
          tilt_q = quat_mul(quat_from_euler_xyz(zero, zero, -yaw), q)
          saved["pos"][new] = robot.data.joint_pos[new]
          saved["vel"][new] = robot.data.joint_vel[new]
          saved["z"][new] = (robot.data.root_link_pos_w[:, 2] - u.scene.env_origins[:, 2])[new]
          saved["quat"][new] = tilt_q[new]
          done |= new
    print(f"{vin} V: {int(done.sum())} de {n} llegan a estar de pie")
    pos.append(saved["pos"][done].cpu()); vel.append(saved["vel"][done].cpu()); zs.append(saved["z"][done].cpu()); quats.append(saved["quat"][done].cpu())
    env.close()
  out = {"joint_names": names, "joint_pos": torch.cat(pos), "joint_vel": torch.cat(vel), "root_z": torch.cat(zs), "tilt_quat_wxyz": torch.cat(quats)}
  args.output.parent.mkdir(parents=True, exist_ok=True)
  torch.save(out, args.output)
  print(f"{out['joint_pos'].shape[0]} estados guardados en {args.output}; altura de la raíz {out['root_z'].mean():.4f} m (media)")


if __name__ == "__main__":
  main()
