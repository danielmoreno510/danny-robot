"""
Busca secuencias sin realimentación para levantarse del suelo en el modelo sacado del CAD (`model/danny.xml`), con los servos BAM del
HD-1910. Sirve para ver si M2 es posible con estos brazos, rangos y pares; quien lo hace en el robot es la política entrenada.

Tres tareas, cada una desde el robot tumbado y quieto:
- `prone`, levantarse boca abajo, y `supine`, boca arriba: cinco posturas simétricas, iguales en los dos lados (el modelo refleja los
  ejes del lado derecho), con cadera pitch, rodilla, tobillo pitch, hombro pitch y hombro roll.
- `roll`, girarse de boca arriba a boca abajo: tres posturas asimétricas, con cadera roll, cadera pitch, rodilla, hombro pitch y
  hombro roll de cada lado por su cuenta.
Cada postura lleva también lo que se tarda en llegar a ella (de 0,2 a 1 s), con interpolación lineal. Después, la postura cero, a la
que llega en 0,8 s y que mantiene 1,5 s. La busca el método de entropía cruzada, con varias semillas, hasta la primera que cumple.
Cada intento se juega desde cuatro caídas casi iguales (el tronco 0,1 rad más o menos inclinado al caer, y girado sobre el suelo), y
en tres de ellas con un error fijo de unos 0,02 rad en cada ángulo objetivo: una secuencia sin realimentación queda fácilmente al
filo. Como la búsqueda se ajusta a esas cuatro, el margen se mide aparte, con 20 intentos con un error al azar distinto en cada servo.

Criterios (fijados antes de buscar), al final de la espera:
- Levantarse: el tronco inclinado menos de 0,2 rad, su centro de masa al 95 % o más de la altura de pie, y solo las plantas tocando
  el suelo.
- Girarse: boca abajo, con el pecho a menos de 0,3 rad de mirar al suelo.
- Girarse y levantarse, seguidos (con las dos secuencias guardadas): el de levantarse, empezando donde deja el giro. Al buscar
  levantarse con un giro ya guardado, una semilla solo vale si cumple también así; por eso conviene buscar `roll` antes que `prone`.
Cumple si cumple desde las cuatro caídas en la condición en la que se buscó (7,4 V, o la de `--volts`; masa ×1 y rozamiento 0,8). Con
6 V, 8,4 V, ±10 % de masa y rozamiento de 0,5 o 1,2 (una sola cosa cambiada) solo se informa: eso se le pide a la política.
En la cadena se mide también la corriente de cada rama del bus (cada pierna, cada brazo y el cuello), que pasa por el conector AMP 2.0
de su primer cable: pico y la mayor media cuadrática en 1 s. Criterio, fijado el 7 de diciembre antes de medir: 2 A o menos en 1 s por
rama (E: lo que aguanta un contacto de conector de 2 mm de paso, como el JST PH; el del servo no tiene hoja de datos).

Escribe `results/get_up_<tarea>.json`, y con `--volts` otra tensión, en otro archivo. Con `--evaluate` no busca: vuelve a evaluar lo
guardado. Con `--show` reproduce la secuencia guardada en el visor (en macOS, con mjpython).
"""

import argparse
import dataclasses
import json
import multiprocessing
import time

import mujoco
import numpy as np

import hd1910
from robot_simulation import BRANCHES, SIDES, VOLTS, Robot

RESULTS = hd1910.ROOT / "results"
DURATION_S = (0.2, 1.0)  # lo que se tarda en llegar a cada postura
FIRST_DURATION_S = 0.5  # duración de partida en la búsqueda
RETURN_S = 0.8
HOLD_S = 1.5
SETTLE_S = 2.0
MAX_TILT = 0.2  # rad, de pie
MAX_FACE_DOWN = 0.3  # rad, boca abajo
MIN_HEIGHT = 0.95  # fracción de la altura de pie
BALANCE_EVERY = 10  # pasos entre medidas del equilibrio
BALANCE_SCALE = 0.03  # m
STARTS = ((0.0, 0.0), (0.1, 0.3), (-0.1, -0.3), (0.05, 1.5))  # caídas: (rad más de inclinación, rad de rumbo)
TARGET_ERROR = 0.02  # rad, desviación del error fijo en los ángulos objetivo de las caídas 2 a 4
RANDOM_DRAWS = 20  # intentos con error al azar para medir el margen
GOAL_SCORE = {"stand": 4.2, "prone": 3.2}  # puntuación media que solo se alcanza cumpliendo desde todas las caídas
CONDITIONS = {"nominal": {}, "6 V": {"volts": 6.0}, "8,4 V": {"volts": 8.4}, "masa +10 %": {"mass_scale": 1.1}, "masa −10 %": {"mass_scale": 0.9},
              "rozamiento 0,5": {"friction": 0.5}, "rozamiento 1,2": {"friction": 1.2}}
SYMMETRIC = ("hip_pitch", "knee", "ankle_pitch", "shoulder_pitch", "shoulder_roll")
ROLLING = tuple(f"{side}_{joint}" for side in SIDES for joint in ("hip_roll", "hip_pitch", "knee", "shoulder_pitch", "shoulder_roll"))


@dataclasses.dataclass(frozen=True)
class Task:
    label: str
    pitch: float  # giro del tronco alrededor de y al empezar: +π/2 boca abajo, −π/2 boca arriba
    joints: tuple  # sin lado, va a los dos; con lado, solo a ese
    guess: list  # punto de partida de la búsqueda: una fila de ángulos por postura, con la duración al final o sin ella
    goal: str  # "stand" o "prone"


TASKS = {  # en este orden: la cadena usa girarse y levantarse boca abajo
    "roll": Task("girarse de boca arriba a boca abajo", -np.pi / 2, ROLLING, [  # izquierda y derecha: cadera roll, pitch, rodilla, hombros
        [0.0, 0.0, 0.0, -1.6, 0.0, 0.5, -1.2, 1.5, -1.6, 0.0], [0.0, 0.0, 0.0, -2.5, 0.0, 0.5, -1.2, 1.5, -1.0, 1.2],
        [0.0, 0.0, 0.0, -1.0, 0.0, 0.0, -0.5, 0.5, 0.0, 0.5]], "prone"),
    "prone": Task("levantarse boca abajo", np.pi / 2, SYMMETRIC, [  # la que encontró una búsqueda desde una sola caída, con duración
        [0.308, 2.4, -0.558, -0.099, 1.463, 0.507], [-1.8, 0.169, -0.894, -1.951, 0.033, 0.625], [-0.795, 2.4, -0.397, -0.337, -0.1, 0.2],
        [0.027, 1.17, -1.05, -0.588, -0.1, 0.213], [0.577, 0.512, -0.674, 0.423, 0.152, 0.504]], "stand"),
    "supine": Task("levantarse boca arriba", -np.pi / 2, SYMMETRIC, [
        [-1.5, 2.4, -0.9, 0.9, 0.3], [-1.5, 2.4, -0.9, 0.9, 0.3], [-1.5, 2.4, -0.9, 0.0, 0.2], [-0.8, 1.6, -0.8, 0.0, 0.1],
        [-0.4, 0.8, -0.4, 0.0, 0.0]], "stand"),
}


class Simulation:
    """El modelo con servos BAM, empezando del robot ya tumbado y quieto."""

    def __init__(self, task, volts=VOLTS, **change):
        self.task = TASKS[task]
        self.robot = Robot(volts, **change)
        self.model, self.data, self.servos = self.robot.model, self.robot.data, self.robot.servos
        names = self.robot.joints
        self.columns = [[names.index(name)] if name in names else [names.index(f"{side}_{name}") for side in SIDES]
                        for name in self.task.joints]
        ranges = np.array([self.model.jnt_range[1 + columns[0]] for columns in self.columns])
        self.low, self.high = ranges[:, 0], ranges[:, 1]
        self.torso, self.plants = self.robot.torso, self.robot.plants
        arms = {self.model.body(f"{side}_arm").id for side in SIDES}
        self.supports = self.plants | {geom for geom in range(self.model.ngeom) if self.model.geom_bodyid[geom] in arms}
        self.plant_list = sorted(self.plants)
        self.stand_height = self.settle(0.0)
        self.starts = [self.settle(self.task.pitch + tilt, heading) for tilt, heading in STARTS]
        errors = np.random.default_rng(0).normal(0.0, TARGET_ERROR, (len(STARTS), len(self.task.guess), len(self.task.joints)))
        errors[0] = 0.0
        self.errors = np.concatenate([errors, np.zeros((len(STARTS), len(self.task.guess), 1))], axis=2)  # la duración, sin error

    def settle(self, pitch, heading=0.0):
        """Deja caer el robot con el tronco girado `pitch` alrededor de y, y `heading` alrededor de z, y los servos en cero. De pie (0) devuelve la altura del
        centro de masa del tronco; tumbado, el estado para empezar cada intento."""
        self.servos.reset(self.data)
        rotation = np.array([[np.cos(heading), -np.sin(heading), 0], [np.sin(heading), np.cos(heading), 0], [0, 0, 1]]) @ np.array(
            [[np.cos(pitch), 0, np.sin(pitch)], [0, 1, 0], [-np.sin(pitch), 0, np.cos(pitch)]])
        mujoco.mju_mat2Quat(self.data.qpos[3:7], rotation.ravel())
        if pitch:  # centro de masa del tronco a 9 cm: cae unos centímetros sin tocar el suelo al empezar
            self.data.qpos[:3] = np.array([0, 0, 0.09]) - rotation @ self.model.body_ipos[self.torso]
        zero = np.zeros(self.model.nu)
        for _ in range(round(SETTLE_S / self.model.opt.timestep)):
            self.servos.step(self.data, zero)
        return self.snapshot() if pitch else float(self.data.xipos[self.torso][2])

    def snapshot(self):
        state = np.zeros(mujoco.mj_stateSize(self.model, mujoco.mjtState.mjSTATE_INTEGRATION))
        mujoco.mj_getState(self.model, self.data, state, mujoco.mjtState.mjSTATE_INTEGRATION)
        return state, self.model.dof_frictionloss.copy()

    def restore(self, snapshot):
        state, friction = snapshot
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_setState(self.model, self.data, state, mujoco.mjtState.mjSTATE_INTEGRATION)
        self.model.dof_frictionloss[:] = friction
        mujoco.mj_forward(self.model, self.data)

    def clip(self, plan):
        """Plan de (postura: ángulos y duración) dentro de los rangos."""
        plan = np.array(plan, dtype=float).reshape(len(self.task.guess), len(self.task.joints) + 1)
        return np.hstack([np.clip(plan[:, :-1], self.low, self.high), np.clip(plan[:, -1:], *DURATION_S)])

    def targets(self, plan, offsets=None):
        """Objetivo de cada servo en cada paso: de cero por las posturas y de vuelta a cero, y la espera. `offsets` suma a cada
        postura un error por servo (una fila de `nu` por postura)."""
        plan = self.clip(plan)
        poses = np.zeros((len(plan) + 2, self.model.nu))
        for index, columns in enumerate(self.columns):
            poses[1:-1, columns] = plan[:, [index]]
        if offsets is not None:
            poses[1:-1] += offsets
        times = np.cumsum([0.0] + list(plan[:, -1]) + [RETURN_S])
        steps = round((times[-1] + HOLD_S) / self.model.opt.timestep)
        clock = np.arange(steps) * self.model.opt.timestep
        full = np.stack([np.interp(clock, times, poses[:, servo]) for servo in range(self.model.nu)], axis=1)
        return full, clock >= times[-1]

    def used_servos(self):
        return sorted(column for columns in self.columns for column in columns)

    def balance(self):
        """De 0 a 1: cuánto está el centro de masa del robot sobre los pies, con el suelo tocando solo pies y manos. Guía la búsqueda
        hacia pasar el peso a los pies; sentado sobre la cadera da 0."""
        touching = self.robot.floor_contacts()
        if not touching & self.plants or not touching <= self.supports:
            return 0.0
        feet = self.data.geom_xpos[self.plant_list].mean(axis=0)
        distance = np.linalg.norm(self.data.subtree_com[self.torso][:2] - feet[:2])
        return float(np.exp(-(distance / BALANCE_SCALE) ** 2))

    def aim(self):
        """Coseno entre el tronco y la meta: su eje z hacia arriba para levantarse, su eje x (el pecho) hacia el suelo para girarse."""
        rotation = self.data.xmat[self.torso]
        return float(rotation[8]) if self.task.goal == "stand" else -float(rotation[6])

    def run(self, plan, start, frames=None, offsets=None):
        """Juega la secuencia desde el estado `start`; devuelve puntuación y resultado final. Con `frames`, guarda qpos para el visor;
        con `offsets`, el error de cada servo (ver `targets`)."""
        self.restore(start)
        targets, holding = self.targets(plan, offsets)
        score_hold, best_aim, best_balance = 0.0, -1.0, 0.0
        standing = self.task.goal == "stand"
        for step, target in enumerate(targets):
            self.robot.step(target)
            if frames is not None:
                frames.append(self.data.qpos.copy())
            aim = self.aim()
            best_aim = max(best_aim, aim)
            if standing and step % BALANCE_EVERY == 0:
                best_balance = max(best_balance, self.balance())
            if holding[step]:
                height = min(float(self.data.xipos[self.torso][2]) / self.stand_height, 1.0)
                score_hold += aim + (height if standing else 1.0)
        angle = float(np.arccos(np.clip(self.aim(), -1, 1)))
        height = float(self.data.xipos[self.torso][2]) / self.stand_height
        touching = self.robot.floor_contacts()
        if standing:
            done = angle < MAX_TILT and height >= MIN_HEIGHT and touching <= self.plants
        else:
            done = angle < MAX_FACE_DOWN
        score = score_hold / holding.sum() + best_balance + 0.3 * best_aim + (1.0 if done else 0.0)
        others = sorted(self.model.geom(geom).name for geom in touching - self.plants)
        return score, {"cumple": bool(done), "angulo_a_la_meta_rad": round(angle, 3), "altura": round(height, 3),
                       "otros_contactos": others}

    def run_all(self, plan):
        """Juega la secuencia desde cada caída; devuelve la puntuación media, si cumple desde todas y el resultado de cada una."""
        plan = self.clip(plan)
        results = [self.run(plan + error, start) for start, error in zip(self.starts, self.errors)]
        return float(np.mean([score for score, _ in results])), all(result["cumple"] for _, result in results), [r for _, r in results]


WORKER = {}


def start_worker(task, volts):
    WORKER["simulation"] = Simulation(task, volts)


def evaluate(plan):
    return WORKER["simulation"].run_all(plan)[0]


def search(task, seed, generations, population, pool):
    guess = np.array(TASKS[task].guess, dtype=float)
    joints = len(TASKS[task].joints)
    keyframes = len(guess)
    if guess.shape[1] == joints:
        guess = np.hstack([guess, np.full((keyframes, 1), FIRST_DURATION_S)])
    random = np.random.default_rng(seed)
    mean = guess.ravel()
    sigma = np.tile(np.append(np.full(joints, 0.6), 0.2), keyframes)
    elite = max(2, population // 6)
    best, best_score = mean.copy(), -np.inf
    for generation in range(generations):
        samples = mean + sigma * random.standard_normal((population, mean.size))
        samples[0] = best
        scores = np.array(pool.map(evaluate, samples))
        order = np.argsort(scores)[::-1]
        if scores[order[0]] > best_score:
            best, best_score = samples[order[0]].copy(), float(scores[order[0]])
        chosen = samples[order[:elite]]
        mean = 0.7 * chosen.mean(axis=0) + 0.3 * mean
        sigma = np.maximum(0.7 * chosen.std(axis=0) + 0.3 * sigma, 0.03)
        print(f"{task} semilla {seed} generación {generation}: mejor {best_score:.3f}, media {scores.mean():.3f}", flush=True)
        if best_score > GOAL_SCORE[TASKS[task].goal]:
            break
    return best, best_score


def result_path(task, volts=VOLTS):
    return RESULTS / (f"get_up_{task}.json" if volts == VOLTS else f"get_up_{task}_{volts:g}v.json")


def saved_plan(task, volts=VOLTS):
    report = json.loads(result_path(task, volts).read_text(encoding="utf-8"))
    return np.array([[pose[joint] for joint in TASKS[task].joints] + [pose["s"]] for pose in report["posturas"]])


def show(task, volts):
    import mujoco.viewer
    simulation = Simulation(task, volts)
    frames = []
    simulation.run(saved_plan(task, volts), simulation.starts[0], frames)
    with mujoco.viewer.launch_passive(simulation.model, simulation.data) as viewer:
        while viewer.is_running():
            for qpos in frames:
                if not viewer.is_running():
                    break
                simulation.data.qpos[:] = qpos
                mujoco.mj_forward(simulation.model, simulation.data)
                viewer.sync()
                time.sleep(simulation.model.opt.timestep)
            time.sleep(1.0)


def random_errors(task, volts, plan, draws=RANDOM_DRAWS):
    """En cuántos de `draws` intentos cumple, cada uno desde una de las caídas y con su propio error al azar en cada servo, distinto
    en cada lado. Es la prueba del margen: la búsqueda no lo ve."""
    simulation = Simulation(task, volts)
    random = np.random.default_rng(1)
    used = simulation.used_servos()
    risen = 0
    for draw in range(draws):
        offsets = np.zeros((len(plan), simulation.model.nu))
        offsets[:, used] = random.normal(0.0, TARGET_ERROR, (len(plan), len(used)))
        risen += simulation.run(plan, simulation.starts[draw % len(simulation.starts)], offsets=offsets)[1]["cumple"]
    return draws, risen


def roll_and_rise(volts, change, rise_plan):
    """Girarse desde cada caída boca arriba con la secuencia guardada a `volts`, y levantarse con `rise_plan` desde donde queda: si
    se levanta en cada caída, y la corriente por rama."""
    roll, rise = Simulation("roll", **change), Simulation("prone", **change)
    roll.robot.log_currents()
    rise.robot.currents = roll.robot.currents  # una sola serie: girarse y, a continuación, levantarse
    results = []
    for start, roll_error, rise_error in zip(roll.starts, roll.errors, rise.errors):  # con el mismo error que cada caída
        rolled = roll.run(saved_plan("roll", volts) + roll_error, start)[1]
        results.append(rolled["cumple"] and rise.run(rise_plan + rise_error, roll.snapshot())[1]["cumple"])
    return results, roll.robot.current_summary()


def rises_after_roll(volts, plan):
    """Para la búsqueda de levantarse: si, con un giro ya guardado, la secuencia también levanta al robot en las cuatro caídas desde
    donde lo deja el giro. Sin giro guardado, no se mira."""
    if not result_path("roll", volts).exists():
        return True
    return all(roll_and_rise(volts, {"volts": volts}, Simulation("prone", volts).clip(plan))[0])


def check_chain(volts):
    """Girarse desde cada caída boca arriba y levantarse desde donde queda, con las secuencias buscadas a `volts`, en cada
    condición. Lo guarda en `get_up_chain.json` (o con la tensión en el nombre)."""
    report = {"tarea": "girarse de boca arriba y levantarse", "tension_de_busqueda_V": volts, "condiciones": {}}
    for label, change in CONDITIONS.items():
        results, currents = roll_and_rise(volts, {"volts": volts} | change, saved_plan("prone", volts))
        report["condiciones"][label] = {"cumple": all(results), "caidas_que_se_levantan": sum(results), "caidas": len(results),
                                        "corriente_por_rama": currents}
        worst = max(BRANCHES, key=lambda branch: currents[branch]["rms_1s_A"])
        print(f"Girarse y levantarse, {label}: {sum(results)} de {len(results)} caídas; corriente, {worst}: pico "
              f"{currents[worst]['pico_A']} A, {currents[worst]['rms_1s_A']} A en 1 s; total {currents['total']['pico_A']} A")
    report["cumple"] = report["condiciones"]["nominal"]["cumple"]
    path = result_path("chain", volts)
    path.write_text(json.dumps(report, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print(f"Girarse y levantarse: {'cumple' if report['cumple'] else 'NO cumple'}. Guardado en {path.relative_to(hd1910.ROOT)}")
    return report["cumple"]


def evaluate_plan(task, volts, plan, search_scores):
    """Juega la secuencia en cada condición, cambiando solo una cosa respecto a la búsqueda, y con error al azar; escribe el informe."""
    conditions = {}
    for label, change in CONDITIONS.items():
        _, done, results = Simulation(task, **({"volts": volts} | change)).run_all(plan)
        conditions[label] = {"cumple": done, "caidas": results}
        print(f"{TASKS[task].label}, {label}: {'cumple' if done else 'NO cumple'} "
              f"({sum(result['cumple'] for result in results)} de {len(results)} caídas)")
    draws, risen = random_errors(task, volts, plan)
    print(f"{TASKS[task].label}, con error al azar en cada servo: {risen} de {draws}")
    found = conditions["6 V" if volts == 6.0 else "nominal"]["cumple"]  # la condición en la que se buscó
    criterion = ({"inclinacion_max_rad": MAX_TILT, "altura_min": MIN_HEIGHT, "contactos": "solo las plantas"}
                 if TASKS[task].goal == "stand" else {"pecho_al_suelo_max_rad": MAX_FACE_DOWN})
    report = {
        "tarea": TASKS[task].label,
        "criterio": criterion | {"condicion": f"buscada a {volts:g} V, masa ×1 y rozamiento 0,8; en cada condición cambia una sola cosa"},
        "secuencia": {"vuelta_a_cero_s": RETURN_S, "espera_s": HOLD_S},
        "cumple": found,
        "posturas": [dict(zip(TASKS[task].joints + ("s",), pose.tolist())) for pose in plan],  # rad y s, sin redondear: al filo, cuenta
        "puntuacion": search_scores,
        "condiciones": conditions,
        "error_al_azar_por_servo": {"desviacion_rad": TARGET_ERROR, "intentos": draws, "cumple_en": risen},
    }
    result_path(task, volts).write_text(json.dumps(report, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print(f"{TASKS[task].label}: {'cumple' if found else 'NO cumple'} a {volts:g} V. "
          f"Guardado en {result_path(task, volts).relative_to(hd1910.ROOT)}")
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("tasks", nargs="*", choices=list(TASKS), help="tareas; sin ninguna, todas")
    parser.add_argument("--seeds", type=int, default=10)
    parser.add_argument("--generations", type=int, default=120)
    parser.add_argument("--population", type=int, default=60)
    parser.add_argument("--volts", type=float, default=VOLTS,
                        help="tensión con la que se busca; con otra que 7,4 V el informe lleva la tensión en el nombre")
    parser.add_argument("--evaluate", action="store_true", help="no busca: vuelve a evaluar las secuencias guardadas")
    parser.add_argument("--show", action="store_true", help="reproduce la secuencia guardada en el visor")
    arguments = parser.parse_args()
    arguments.tasks = arguments.tasks or list(TASKS)
    if arguments.show:
        show(arguments.tasks[0], arguments.volts)
        return
    found = {}
    for task in arguments.tasks:
        if arguments.evaluate:
            plan = saved_plan(task, arguments.volts)
            scores = json.loads(result_path(task, arguments.volts).read_text(encoding="utf-8"))["puntuacion"]
        else:
            with multiprocessing.Pool(initializer=start_worker, initargs=(task, arguments.volts)) as pool:
                tries = []
                for seed in range(arguments.seeds):  # hasta la primera semilla que lo consigue, también tras el giro
                    tries.append(search(task, seed, arguments.generations, arguments.population, pool))
                    if tries[-1][1] > GOAL_SCORE[TASKS[task].goal] and (task != "prone" or rises_after_roll(arguments.volts, tries[-1][0])):
                        break
                    if task == "prone":  # la que no se levanta tras el giro, al final de la lista
                        tries[-1] = (tries[-1][0], min(tries[-1][1], GOAL_SCORE["stand"]))
            plan, score = max(tries, key=lambda item: item[1])
            plan = Simulation(task, arguments.volts).clip(plan)
            scores = {"mejor": round(score, 3), "por_semilla": [round(item[1], 3) for item in tries]}
        found[task] = evaluate_plan(task, arguments.volts, plan, scores)
    if all(result_path(task, arguments.volts).exists() for task in ("roll", "prone")):
        found["cadena"] = check_chain(arguments.volts)
    if not all(found.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
