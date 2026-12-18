from pathlib import Path
import hashlib, json, shutil
r=Path(__file__).resolve().parent
m=json.loads((r/"previous_manifest.json").read_text())
oldentries={e["path"]:e for e in m["files"]}
guards=dict(m["dependency_guards"])
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
sources={}
for path in (r/"host").rglob("*.py"): sources[str(path.relative_to(r/"host"))]=path
for name in ("values.py","carstate.py","carcontroller.py","interface.py","fingerprint.py","hg_controller.py","beta_config.py","selection.py"):
 sources["opendbc_repo/opendbc/car/hyundai_hg/"+name]=r/"opendbc_repo/opendbc/car/hyundai_hg"/name
sources["opendbc_repo/opendbc/car/torque_data/params.toml"]=r/"opendbc_repo/opendbc/car/torque_data/params.toml"
sources["opendbc_repo/opendbc/safety/modes/hyundai_hg.h"]=r/"opendbc_repo/opendbc/safety/modes/hyundai_hg.h"
sources["opendbc_repo/opendbc/safety/safety.h"]=r/"opendbc_repo/opendbc/safety/safety.h"
# The release export ships precompiled Panda applications, not firmware build sources.
# Keep the complete build sources in the review package; install only the application.
for path in ("board/obj/panda.bin.signed",):
 sources["panda/"+path]=r/"panda"/path
entries=[]
for rel,source in sorted(sources.items()):
 if rel in oldentries: before=oldentries[rel]["before_sha256"]
 elif rel in guards: before=guards[rel]
 else:
  base=r/"reference"/rel
  before=sha(base) if base.is_file() else None
 destination=r/"payload"/rel
 destination.parent.mkdir(parents=True,exist_ok=True)
 shutil.copy2(source,destination)
 entries.append({"path":rel,"before_sha256":before,"after_sha256":sha(source)})
 guards.pop(rel,None)
for rel,e in oldentries.items():
 if rel not in sources:
  guards[rel]=e["after_sha256"]
for path in (r/"release_host").rglob("*.py"):
 rel=str(path.relative_to(r/"release_host"))
 if rel not in sources: guards[rel]=sha(path)
firmware=dict(m["firmware"])
fw=r/"panda/board/obj/panda.bin.signed"
firmware.update(sha256=sha(fw),bytes=fw.stat().st_size,version=(r/"panda/board/obj/version").read_text().strip())
manifest={
 "version":"0.3.11","installer_revision":15,"build_id":"HG-LATERAL-BETA-0.3.11","phase":"experimental-lateral-controller",
 "base_repository":m["base_repository"],"base_commit":m["base_commit"],
 "source_master_commit":m["source_master_commit"],"panda_source_commit":m["panda_source_commit"],
 "opendbc_source_commit":m["opendbc_source_commit"],
 "requires":"Pinned sunnypilot base plus exact installed HG v0.3.10; deploy.py --apply only",
 "bus_topology":{"car":0,"camera":None,"unused":[1],"mdps":2,"relay_pair":[0,2],
                 "speed_spoof":True,"speed_sources":["EMS11 0x316 byte6","CLU1 0x4F0 bits8..16"],
                 "mdps_speed_floor_kph":60,"preserve_higher_real_speed":True},
 "camera_independent":{"fingerprint_excludes":[584,1288,592],
                       "host_neutral_248_bootstrap":True,"steering_requires_live_mdps_250":True,
                       "physical_camera_free_startup_validated":False},
 "hardware":m["hardware"],"files":entries,"dependency_guards":guards,"firmware":firmware,
 "limits":{"max_torque_counts":384,"safety_param":12672,"rate_up_counts_per_frame":4,"rate_down_counts_per_frame":6,
           "nominal_rate_hz":100,"min_active_speed_kph":0,"min_engage_speed_kph":0,"max_development_speed_kph":90,
           "driver_override_counts":150,"driver_allowance_counts":50,"driver_multiplier":2,
           "native_tx_period_budget_us":8000,"native_tx_jitter_credit_us":5000,"native_tx_hard_floor_us":3000,
           "comms_admission_interval_us":8000,
           "brake_behavior":"continue_lateral_only",
           "driver_behavior":"pause_torque_keep_engaged",
           "driver_resume_below_counts":100,"driver_release_stable_us":300000,
           "native_driver_response_deadline_us":50000,
           "physical_limits_validated":False},
 "shipping_behavior":"Explicit beta selection; physical LKAS enable; normal controlsd PID; no pedal/cruise TX",
 "physical_vehicle_validation":False,"road_ready_claim":False
}
(r/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
print(json.dumps({"payload_files":len(entries),"dependency_guards":len(guards),"firmware":firmware["version"],"firmware_bytes":firmware["bytes"]}))
