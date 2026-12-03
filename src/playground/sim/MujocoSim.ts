import loadMujoco from 'mujoco';
import type { MainModule, MjData, MjModel } from 'mujoco';
import type { SceneConfig } from '../data/types';

/** Thin wrapper around the MuJoCo WASM model/data pair for the tabletop scene. */
export class MujocoSim {
  private constructor(
    readonly mj: MainModule,
    readonly model: MjModel,
    readonly data: MjData,
    readonly config: SceneConfig,
  ) {}

  paused = false;
  /** Called before every physics step (e.g. the robot executor). */
  controller: (() => void) | null = null;
  private accumulator = 0;

  static async load(config: SceneConfig, baseUrl: string): Promise<MujocoSim> {
    const [mj, bytes] = await Promise.all([
      loadMujoco() as Promise<MainModule>,
      fetch(new URL(config.model, baseUrl)).then((r) => {
        if (!r.ok) throw new Error(`Failed to fetch ${config.model}: ${r.status}`);
        return r.arrayBuffer();
      }),
    ]);
    return MujocoSim.fromBytes(mj, new Uint8Array(bytes), config);
  }

  static fromBytes(mj: MainModule, bytes: Uint8Array, config: SceneConfig): MujocoSim {
    const path = `/${config.id.replace(/[^a-zA-Z0-9_-]/g, "_")}.mjb`;
    mj.FS.writeFile(path, bytes);
    const vfs = new mj.MjVFS();
    const model = mj.MjModel.mj_loadBinary(path, vfs);
    vfs.delete();
    const data = new mj.MjData(model);
    const sim = new MujocoSim(mj, model, data, config);
    sim.reset();
    return sim;
  }

  id(type: 'body' | 'joint' | 'camera' | 'geom', name: string): number {
    const obj = {
      body: this.mj.mjtObj.mjOBJ_BODY,
      joint: this.mj.mjtObj.mjOBJ_JOINT,
      camera: this.mj.mjtObj.mjOBJ_CAMERA,
      geom: this.mj.mjtObj.mjOBJ_GEOM,
    }[type].value;
    const i = this.mj.mj_name2id(this.model, obj, name);
    if (i < 0) throw new Error(`Unknown ${type} '${name}'`);
    return i;
  }

  bodyName(id: number): string {
    return this.mj.mj_id2name(this.model, this.mj.mjtObj.mjOBJ_BODY.value, id) ?? '';
  }

  /** Reset to the scene configuration: robot at home, objects at their configured poses. */
  reset(): void {
    this.controller = null;
    const { mj, model, data, config } = this;
    mj.mj_resetData(model, data);
    const qpos = data.qpos as Float64Array;
    config.robot.joints.forEach((j, i) => {
      qpos[model.jnt_qposadr[this.id('joint', j)]] = config.robot.home[i];
    });
    (data.ctrl as Float64Array).set(config.robot.homeCtrl);
    const hidden = new Set(config.hidden ?? []);
    let parked = 0;
    for (const [name, pose] of Object.entries(config.objects)) {
      const adr = model.jnt_qposadr[this.id('joint', name)];
      if (hidden.has(name)) {
        // Out of the scene: on the floor behind the robot, well outside the camera view and the robot's reach.
        qpos.set([-1.4, -1.2 + 0.35 * parked++, -0.6], adr);
        qpos.set([1, 0, 0, 0], adr + 3);
        continue;
      }
      qpos.set(pose.pos, adr);
      qpos.set(pose.quat, adr + 3);
    }
    mj.mj_forward(model, data);
    this.accumulator = 0;
  }

  /** Advance simulated time by up to `dt` seconds of wall-clock time. */
  advance(dt: number): void {
    if (this.paused) return;
    const h = this.model.opt.timestep;
    this.accumulator += Math.min(dt, 1 / 20);
    while (this.accumulator >= h) {
      this.controller?.();
      this.mj.mj_step(this.model, this.data);
      this.accumulator -= h;
    }
  }

  get time(): number {
    return this.data.time;
  }

  dispose(): void {
    this.data.delete();
    this.model.delete();
  }
}
