"""Headless wall trials using the installed BlueBoat controllers, allocator and CasADi plant."""
import argparse
import csv
import hashlib
import io
import itertools
import inspect
import json
import math
import os
import platform
import tempfile
import zipfile
from pathlib import Path
from time import perf_counter_ns

import casadi as ca
import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.node import Node
from rclpy.parameter import Parameter
from ros2_control_blue_reach_5 import _blueboat_surface as motor
from simlab.controllers.blueboat import BlueBoatSurfaceController, BlueBoatWallIOFLController
from simlab.dynamics_profiles import resolve_robot_dynamics_profile, vehicle_dynamics_from_config
from measure import FIELDS, metrics

HERE = Path(__file__).resolve().parent
CONTROLLERS = {"PD": BlueBoatSurfaceController, "IOFL": BlueBoatWallIOFLController}


def csv_file(path, rows):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def selected_params(name, scale):
    if name == "PD":
        return {"position_gain": .5*scale, "speed_gain": 20*scale, "heading_gain": 4*scale**2,
                "yaw_damping": 2*scale, "max_speed": .4, "max_force": 20.,
                "max_yaw_moment": 5.9, "position_tolerance": .1}
    return {"kd": (.5*scale)**2, "kpsi": (.5*scale)**2, "cd": scale, "cpsi": scale}


class Plant:
    def __init__(self):
        self.profile_path = resolve_robot_dynamics_profile("blueboat")
        self.vehicle = json.loads(self.profile_path.read_text())["vehicle"]
        self.model = vehicle_dynamics_from_config(self.vehicle)
        self.lib = Path(get_package_prefix("ros2_control_blue_reach_5")) / "lib/libBlueBoat_xnext.so"
        self.step = ca.external("BlueBoatNext_reg", str(self.lib))
        # The service message lists the scalar model coefficients in hardware packing order.
        fields = self.model.get_fields_and_field_types()
        scalars = [getattr(self.model, key) for key, typ in fields.items() if typ == "double"]
        self.params = ca.DM(scalars + list(self.model.current_velocity))
        assert self.params.numel() == self.step.size1_in(2) == 33
        matrix = self.vehicle["thrust_configuration_matrix"]
        self.y = [-matrix[5][0], -matrix[5][1]]
        self.external = ca.DM.zeros(6)
        assert not any(self.vehicle["current_velocity"])


def run_case(plant, cfg, name, target, condition, scale, changes, run_id):
    opts = dict(cfg, **changes)
    gains = selected_params(name, scale)
    angle = math.radians(opts["wall_heading_deg"])
    wn, we = opts["wall_north_m"], opts["wall_east_m"]
    normal = np.array([math.cos(angle), math.sin(angle)])
    tangent = np.array([-normal[1], normal[0]])
    origin = np.array([wn, we]) + opts["initial_along_m"]*tangent
    state = np.zeros(12)
    state[:2] = origin - opts["initial_distance_m"]*normal
    state[5] = angle + math.radians(opts["initial_heading_deg"])
    state[[6,7,11]] = opts["initial_body_velocity"]
    waypoint = np.zeros(6)
    waypoint[:2] = origin - target*normal
    waypoint[5] = angle
    options = dict(gains)
    if name == "IOFL":
        options.update(wall_north=wn, wall_east=we, wall_heading=angle, distance=float(target))
    namespace = "surface" if name == "PD" else "wall_iofl"
    overrides = [Parameter(f"{namespace}.{key}", value=float(value)) for key,value in options.items()]
    node = Node("blueboat_trial", parameter_overrides=overrides, enable_rosout=False,
                start_parameter_services=False, use_global_arguments=False)
    try:
        ctrl = CONTROLLERS[name](node)
        if name == "IOFL":
            ctrl.vehicle_dynamics = plant.model
        hz = opts["hz"]
        dt = 1./hz
        steps = round(opts["duration_s"]*hz)
        marker = opts["fault_onset_s"]
        if (steps <= 0 or not math.isclose(steps/hz, opts["duration_s"])
                or not math.isclose(round(marker*hz)/hz, marker) or not 0 <= marker < opts["duration_s"]):
            raise ValueError("Horizon and analysis marker must lie on the simulation grid")
        power = opts["conditions"][condition]
        ref_zero = np.zeros(6)
        samples = np.empty((steps+1,len(FIELDS)))
        reasons = {"":0}
        # Warm up before timing. Both feedback laws are memoryless.
        ctrl.vehicle_controller(state, waypoint, ref_zero, ref_zero, dt)
        for k in range(steps+1):
            t = k/hz
            distance = np.dot(normal, np.array([wn,we])-state[:2])
            theta = math.atan2(math.sin(state[5]-angle), math.cos(state[5]-angle))
            if k < steps:
                start = perf_counter_ns()
                cmd = ctrl.vehicle_controller(state, waypoint, ref_zero, ref_zero, dt)
                elapsed = (perf_counter_ns()-start)/1000
                reason = getattr(ctrl, "fallback", "")
                flag = reasons.setdefault(reason, len(reasons))
                rho = power if k >= round(marker*hz) else [1.,1.]
                req, lim, delivered, gamma, applied = motor.allocate(
                    cmd[0], cmd[5], plant.y, rho, opts["power_exponent"])
            else:
                elapsed = np.nan  # Terminal feedback sample; previous input held up to this time.
            samples[k] = [t, *state[[0,1,5,6,7,11]], distance, distance-target, theta,
                          cmd[0],cmd[5], *req,*lim,*delivered,*rho,*gamma,applied[0],applied[5],
                          req[0]!=lim[0],req[1]!=lim[1],flag,elapsed]
            if k < steps:
                state = plant.step(state, applied, plant.params, dt, plant.external).full().ravel()
        if not np.isfinite(samples[:,:-1]).all():
            raise ValueError(f"Nonfinite trajectory in {run_id}")
    finally:
        node.destroy_node()
    meta = dict(run=run_id, controller=name, target_m=target, condition=condition,
                gains=gains, scale=scale, power_after_onset=power, fault_onset_s=marker,
                initial_distance_m=opts["initial_distance_m"], initial_heading_deg=opts["initial_heading_deg"],
                initial_along_m=opts["initial_along_m"], waypoint_ned=waypoint.tolist(),
                initial_body_velocity=opts["initial_body_velocity"], fallback_codes=reasons, fields=FIELDS)
    return meta, samples


def write_log(archive, group, meta, samples):
    buf = io.BytesIO()
    np.savez_compressed(buf, samples=samples, metadata=json.dumps(meta))
    path = f"{group}/{meta['run']}.npz"
    archive.writestr(path,buf.getvalue())
    meta["log"] = path
    return metrics(meta,dict(zip(FIELDS,samples.T)))


def allocator_checks(plant, cfg):
    step = 1/cfg["hz"]
    state = np.zeros(12)
    state[[5,6,7,11]] = [.12,.25,-.16,.08]
    worst = 0.
    for fx,mz in ((5.,0.), (29.,-4.), (-8.,5.), (-23.,-.7)):
        req, limited, delivered, _, applied = motor.allocate(fx,mz,plant.y,[1,1],2/3)
        # Original allocator, including saturation. Compare both wrench and next plant state.
        yp,ys = plant.y
        port = (mz+ys*fx)/(ys-yp)
        original = np.clip([port,fx-port],-10,10)
        expected = np.array([sum(original),0,0,0,0,-np.dot(plant.y,original)])
        np.testing.assert_allclose(applied,expected,atol=1e-12)
        difference = plant.step(state,applied,plant.params,step,plant.external) - plant.step(state,expected,plant.params,step,plant.external)
        worst = max(worst,float(np.max(np.abs(difference.full()))))
        np.testing.assert_allclose(delivered,limited)
    for sign in (1,-1):
        for fraction in (.5,.75):
            p = motor.allocate(sign*5.,0.,plant.y,[fraction,1],cfg["power_exponent"])
            s = motor.allocate(sign*5.,0.,plant.y,[1,fraction],cfg["power_exponent"])
            np.testing.assert_allclose([p[2][1],s[2][0]],[p[1][1],s[1][0]])
            np.testing.assert_allclose(p[2],s[2][::-1])
            np.testing.assert_allclose([p[4][0],p[4][5]],[s[4][0],-s[4][5]])
            assert np.sign(p[2][0]) == sign
    return worst


def execute(args, out):
    cfg = json.loads(args.config.read_text())
    plant = Plant()
    versions = {"plant_path":str(plant.lib), "profile_path":str(plant.profile_path),
                "casadi":ca.__version__, "numpy":np.__version__, "python":platform.python_version(),
                "architecture":platform.machine(), "machine":platform.node()}
    for key,path in (("plant",plant.lib),("allocator",Path(motor.__file__)),("profile",plant.profile_path),
                     ("controllers",Path(inspect.getfile(BlueBoatWallIOFLController))),
                     ("runner",Path(__file__)),("config",args.config)):
        versions[key+"_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    manifest = dict(settings=cfg, versions=versions, vehicle=plant.vehicle, log_fields=FIELDS,
                    calibration_rule="maximize sustained stops, minimize mean requested N²·s, then nearest baseline scale",
                    upstream={"uvms-simulator":"5a70a33e49f7e342523591385f95a5394f35442a",
                              "uvms-simlab":"fa66d0c59564528aafda4bed54fdf2097a760276"},
                    power_model="modeled shaft power remaining; signed limited thrust times rho^exponent",
                    feedback="direct simulated state; still water, zero external load, no added noise",
                    calibration=[], diagnostics=[], scored=[])
    manifest["healthy_next_state_max_difference"] = allocator_checks(plant,cfg)
    assert manifest["healthy_next_state_max_difference"] < 1e-12
    def simulate(group, name, target, condition, scale, changes, key):
        meta, data = run_case(plant,cfg,name,target,condition,scale,changes,key)
        row = write_log(archive,group,meta,data)
        manifest[group].append(meta)
        return row, data

    with zipfile.ZipFile(out/"logs.zip","w") as archive:
        if args.action == "case":
            row,_ = simulate("scored",args.controller,args.target,args.condition,args.scale,{},"single")
            csv_file(out/"metrics.csv",[row])
        else:
            # Separate healthy starts. Select by success count, then requested effort, then closeness to defaults.
            selected, calibration = {}, []
            for name in CONTROLLERS:
                candidates = []
                for scale in cfg["calibration_scales"]:
                    trials = []
                    for i,case in enumerate(cfg["calibration_cases"]):
                        key = f"{name}_scale{scale}_cal{i}"
                        row,_ = simulate("calibration",name,case["target_m"],"healthy",scale,case,key)
                        trials.append(row)
                        calibration.append(dict(scale=scale,**row))
                    candidates.append((-sum(t["success"] for t in trials),
                                       np.mean([t["requested_N2s"] for t in trials]),abs(scale-1),scale))
                selected[name] = min(candidates)[-1]
            manifest["selected_scales"] = selected
            csv_file(out/"calibration.csv",calibration)
            rows = []
            for j,(target,condition) in enumerate(itertools.product(cfg["targets_m"],cfg["conditions"])):
                for name in (list(CONTROLLERS)[::(-1 if j%2 else 1)]):
                    key = f"{name}_{target}m_{condition}"
                    row,_ = simulate("scored",name,target,condition,selected[name],{},key)
                    rows.append(row)
            csv_file(out/"metrics.csv",rows)
            # Check a reflected counterpart against a scored trajectory of each controller.
            diagnostic_target = min(cfg["targets_m"], key=lambda d:abs(d-2))
            for name in CONTROLLERS:
                key = f"{name}_mirrored"
                _, mirror = simulate("diagnostics",name,diagnostic_target,"starboard50",selected[name],
                                     {"initial_heading_deg":-cfg["initial_heading_deg"],
                                      "initial_body_velocity":(np.array(cfg["initial_body_velocity"])*[1,-1,-1]).tolist()},key)
                with np.load(io.BytesIO(archive.read(f"scored/{name}_{diagnostic_target}m_port50.npz"))) as log:
                    original = dict(zip(FIELDS,log["samples"].T))
                reflected = dict(zip(FIELDS,mirror.T))
                for field,sign in (("distance",1),("theta",-1),("u",1),("v",-1),("r",-1)):
                    np.testing.assert_allclose(reflected[field],sign*original[field],rtol=0,atol=2e-8)
                np.testing.assert_allclose(reflected["del_s"],original["del_p"],rtol=0,atol=2e-8)
            row,check = simulate("diagnostics","IOFL",2,"healthy",1.,
                                 {"initial_distance_m":3.,"initial_heading_deg":0.,
                                  "initial_body_velocity":[0,0,0]},"unit_gap_sign")
            start = dict(zip(FIELDS,check[0]))
            np.testing.assert_allclose([start[k] for k in ("fx_cmd","mz_cmd","req_p","req_s")],
                                       [5.,0.,2.5,2.5],atol=1e-12)
            _, guard = simulate("diagnostics","IOFL",2,"healthy",1.,
                                {"initial_heading_deg":90.,"initial_body_velocity":[0,0,0]},"inversion_guard")
            guarded = dict(zip(FIELDS,guard.T))
            assert np.all(guarded["fallback"] > 0) and np.all(guarded["fx_cmd"] == 0) and np.all(guarded["mz_cmd"] == 0)
            print("Selected scales:",selected,"Scored stops:",sum(r["success"] for r in rows),"/",len(rows))
    (out/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action",choices=["suite","case"])
    parser.add_argument("--config",type=Path,default=HERE/"defaults.json")
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--controller",choices=CONTROLLERS,default="IOFL")
    parser.add_argument("--target",type=float,default=2.)
    parser.add_argument("--condition",default="port50")
    parser.add_argument("--scale",type=float,default=1.)
    args = parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    rclpy.init(args=[])
    try:
        with tempfile.TemporaryDirectory(dir=args.out) as temp:
            execute(args,Path(temp))
            for f in Path(temp).iterdir():
                os.replace(f,args.out/f.name)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
