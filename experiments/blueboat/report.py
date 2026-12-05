"""Recalculate the public metrics, contrasts, plots and Markdown from saved samples."""
import argparse
import csv
import json
from pathlib import Path
import shutil
import zipfile
import numpy as np
from figures import figures, NAMES
from measure import metrics, unpack

HERE = Path(__file__).resolve().parent
PREFIX = "assets/blueboat-results/"


def write_csv(path, records):
    with path.open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=records[0],lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def table(head, rows):
    lines=[head,["---"]*len(head),*rows]
    return "\n".join("| "+" | ".join(str(cell) for cell in line)+" |" for line in lines)


def paired(rows, lookup):
    keys = [key for key in rows[0] if key not in ("run","controller","target_m","condition")]
    result = []
    for row in rows:
        name,d,c = row["controller"],row["target_m"],row["condition"]
        other = NAMES[1-NAMES.index(name)]
        item = {key:row[key] for key in ("run","controller","target_m","condition")}
        for label,ref in (("healthy",lookup[name,d,"healthy"]),("other",lookup[other,d,c])):
            item[label+"_run"] = ref["run"]
            for key in keys:
                current,base=row[key],ref[key]
                item[key+"_minus_"+label] = (current-base if "unreached" not in (current,base)
                                              else "unreached")
        result.append(item)
    return result


def render(source, docs):
    assets=docs/PREFIX
    assets.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((source/"manifest.json").read_text())
    cfg=manifest["settings"]
    conditions=cfg["conditions"]
    targets=cfg["targets_m"]
    target=min(targets,key=lambda d:abs(d-2))
    rows,calibration,logs = [],[],{}
    with zipfile.ZipFile(source/"logs.zip") as archive:
        for group in ("scored","calibration","diagnostics"):
            for rec in manifest[group]:
                meta,log=unpack(archive.read(rec["log"]))
                assert meta["run"]==rec["run"] and len(log["t"])==round(cfg["hz"]*cfg["duration_s"])+1
                if group=="scored":
                    key=(rec["controller"],rec["target_m"],rec["condition"])
                    assert key not in logs
                    logs[key]=log
                    rows.append(metrics(meta,log))
                    # Post-clipping fault invariants hold over all scored samples.
                    for i,side in enumerate(("p","s")):
                        rho=np.where(log["t"]<cfg["fault_onset_s"],1.,conditions[rec["condition"]][i])
                        np.testing.assert_allclose(log["rho_"+side],rho)
                        np.testing.assert_allclose(log["lim_"+side],np.clip(log["req_"+side],-10,10))
                        np.testing.assert_allclose(log["del_"+side],log["lim_"+side]*rho**cfg["power_exponent"])
                    np.testing.assert_allclose(log["fx"],log["del_p"]+log["del_s"])
                    yaw=manifest["vehicle"]["thrust_configuration_matrix"][5]
                    np.testing.assert_allclose(log["mz"],yaw[0]*log["del_p"]+yaw[1]*log["del_s"])
                elif group=="calibration":
                    calibration.append(dict(scale=meta["scale"],**metrics(meta,log)))
    assert set(logs)=={(n,d,c) for n in NAMES for d in targets for c in conditions}
    assert len(rows)==len({r["run"] for r in rows})
    lookup={(r["controller"],r["target_m"],r["condition"]):r for r in rows}
    def pair(c="healthy"):
        return tuple(lookup[n,target,c] for n in NAMES)
    contrasts=paired(rows,lookup)
    write_csv(assets/"metrics.csv",rows)
    write_csv(assets/"paired-contrasts.csv",contrasts)
    write_csv(assets/"calibration.csv",calibration)
    for name in ("manifest.json","logs.zip"):
        if (source/name).resolve()!=(assets/name).resolve():
            shutil.copyfile(source/name,assets/name)
    figures(assets,logs,rows,cfg)
    def link(label,name):
        return f"[{label}]({PREFIX}{name})"
    def plot(label,name):
        return f"[![{label}]({PREFIX}{name})]({PREFIX}{name})"
    counts=table(["Target","PD stops","IOFL stops"],[
        [f"{d:g} m",*[f"{sum(lookup[n,d,c]['success'] for c in conditions)}/{len(conditions)}" for n in NAMES]]
        for d in targets])
    labels={"healthy":"Healthy","port75":"Port 75%","port50":"Port 50%",
            "starboard75":"Starboard 75%","starboard50":"Starboard 50%"}
    def time(row):
        return f"{row['settling_s']:.2f}" if row["success"] else "unreached"
    def delay(row,base):
        if not (row["success"] and base["success"]): return "unreached"
        return f"{row['settling_s']-base['settling_s']:+.2f}"
    hp,hi=pair()
    detail=table(["Modeled power","PD stop (s)","IOFL stop (s)","PD change (s)","IOFL change (s)"],[
        [labels[c],time(p),time(i),delay(p,hp),delay(i,hi)] for c in conditions for p,i in [pair(c)]])
    effort=table(["Controller / fault","Peak request (N)","Requested (N²·s)","Delivered (N²·s)"],[
        [f"{n} / {labels[c]}",f"{r['peak_requested_N']:.2f}",f"{r['requested_N2s']:.2f}",f"{r['delivered_N2s']:.2f}"]
        for c in ("healthy","port50","starboard50") for n in NAMES for r in [lookup[n,target,c]]])
    op,oi=pair("port50"); sp,si=pair("starboard50")
    pdata=next(m["gains"] for m in manifest["scored"] if m["controller"]=="PD")
    idata=next(m["gains"] for m in manifest["scored"] if m["controller"]=="IOFL")
    clip=max(max(r["clip_port_pct"],r["clip_starboard_pct"]) for r in rows)
    fallback=sum(r["fallback_updates"] for r in rows)
    success=sum(r["success"] for r in rows)
    cal_table=table(["Gain scale","PD stops / mean effort","IOFL stops / mean effort"],[
        [str(s),*[f"{sum(x['success'] for x in rr)}/{len(rr)} · {np.mean([x['requested_N2s'] for x in rr]):.1f} N²·s"
                  for n in NAMES for rr in [[x for x in calibration if x["scale"]==s and x["controller"]==n]]]]
        for s in cfg["calibration_scales"]])
    timing=[]
    for n in NAMES:
        us=np.concatenate([v["update_us"][:-1] for k,v in logs.items() if k[0]==n])
        timing.append(f"{n} {np.median(us):.1f}/{np.percentile(us,95):.1f} µs")
    text=(HERE/"results-template.md").read_text()
    longest_target = max(targets)
    longest_healthy = lookup["PD", longest_target, "healthy"]
    longest_port75 = lookup.get(("PD", longest_target, "port75"))
    distance_comparison = ""
    if longest_target != target and longest_port75 and longest_port75["success"] and longest_healthy["success"]:
        distance_comparison = (
            f" At {longest_target:g} m, PD settled in {time(longest_port75)} s with port at 75% power "
            f"and {time(longest_healthy)} s with healthy motors."
        )
    fields=dict(n=len(rows),pairs=len(rows)//2,success=success,failed=len(rows)-success,
        targets=", ".join(f"{d:g}" for d in targets),target=f"{target:g}", hz=cfg["hz"],
        distance_comparison=distance_comparison,
        port_peak_cw=np.rad2deg(np.max(logs["PD",target,"port50"]["theta"])),
        starboard_peak_ccw=-np.rad2deg(np.min(logs["PD",target,"starboard50"]["theta"])),
        initial=cfg["initial_distance_m"],angle=cfg["initial_heading_deg"],
        onset=cfg["fault_onset_s"],end=cfg["duration_s"],counts=counts,detail=detail,effort=effort,
        calibration=cal_table,scale_pd=manifest["selected_scales"]["PD"],scale_io=manifest["selected_scales"]["IOFL"],
        kp=pdata["position_gain"],ku=pdata["speed_gain"],kh=pdata["heading_gain"],kr=pdata["yaw_damping"],
        k=idata["kd"],c=idata["cd"],timing=" and ".join(timing),clip=f"{clip:.3g}",fallback=fallback,
        hp=hp,hi=hi,op=op,oi=oi,sp=sp,si=si,maxover=max(r["overshoot_m"] for r in rows),
        mind=min(r["min_distance_m"] for r in rows),
        mirror=" and ".join(NAMES),pdmm=hp["final_distance_error_m"]*1000,iomm=hi["final_distance_error_m"]*1000,
        efrac=hi["requested_N2s"]/hp["requested_N2s"],rho75=.75**cfg["power_exponent"],rho50=.5**cfg["power_exponent"],
        archive=link("Timestamped logs and per-run gains","logs.zip"),manifest=link("Run manifest","manifest.json"),
        metrics=link("Complete scored metrics (CSV)","metrics.csv"),pairs_csv=link("Paired differences (CSV)","paired-contrasts.csv"),
        cal_csv=link("Calibration scores (CSV)","calibration.csv"),kit=link("Reproduction scripts, instructions and source patches","reproduction.zip"),
        fig1=plot("Wall distance and heading error for both controllers under healthy, port and starboard conditions","wall-approach.png"),
        fig2=plot("Settling time and distance overshoot for every scored run","performance.png"),
        fig3=plot("Requested and delivered thrust by motor and controller during half-power faults","motor-thrust.png"))
    # Double braces enclose substitutions, leaving LaTeX and Markdown syntax intact.
    import re
    text=re.sub(r"\{\{(.*?)\}\}",lambda match:("{"+match[1]+"}").format(**fields),text)
    (docs/"results-and-comparison.md").write_text(text)
    with zipfile.ZipFile(assets/"reproduction.zip","w",compression=zipfile.ZIP_DEFLATED) as kit:
        for path in sorted(HERE.iterdir()):
            if path.suffix in (".py",".json",".md",".gz") and path.is_file():
                kit.write(path,path.name)
    shutil.copyfile(HERE/"README.md",assets/"reproduce.txt")
    print(f"Verified {len(rows)} unique scored runs, {len(rows)//2} complete pairs; generated {assets}.")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--from",type=Path,required=True,dest="source")
    parser.add_argument("--docs",type=Path,required=True)
    args=parser.parse_args()
    render(args.source,args.docs)
