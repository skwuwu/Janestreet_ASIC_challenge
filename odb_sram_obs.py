# SPDX-License-Identifier: Apache-2.0
# odb_sram_obs.py IN.odb METAL.json OUT.odb   (see librelane_plugin_sram_irdrop.py)
#
# Moves every instance of the macros in METAL.json to a copy of its master without
# the obstructions on the given layer that touch no GDS metal, and writes OUT.odb.
import json
import sys

import odb

src, metal_file, dst = sys.argv[-3:]
with open(metal_file) as f:
    spec = json.load(f)
db = odb.dbDatabase.create()
odb.read_db(db, src)
tech = db.getTech()
layer = tech.findLayer(spec["layer"])
scale = tech.getDbUnitsPerMicron() / 1000
lib = odb.dbLib_create(db, "sram_gds_obs", tech, "/")


def rect(b):
    return b.xMin(), b.yMin(), b.xMax(), b.yMax()


def touches(r, metal):
    return any(r[0] <= m[2] and m[0] <= r[2] and r[1] <= m[3] and m[1] <= r[3] for m in metal)


def copy_master(master, metal):
    new = odb.dbMaster_create(lib, master.getName() + "__gds_obs")
    new.setType(master.getType())
    new.setWidth(master.getWidth())
    new.setHeight(master.getHeight())
    new.setOrigin(*master.getOrigin())
    if master.getSymmetryX():
        new.setSymmetryX()
    if master.getSymmetryY():
        new.setSymmetryY()
    for mterm in master.getMTerms():
        term = odb.dbMTerm_create(new, mterm.getName(), mterm.getIoType(), mterm.getSigType())
        for mpin in mterm.getMPins():
            pin = odb.dbMPin_create(term)
            for b in mpin.getGeometry():
                # Guards against a wrong layer number or a GDS of another macro.
                if b.getTechLayer() == layer and not touches(rect(b), metal):
                    sys.exit(f"{master.getName()}/{mterm.getName()}: no GDS metal at pin shape {rect(b)}")
                odb.dbBox_create(pin, b.getTechLayer(), *rect(b))
    dropped = kept = 0
    for b in master.getObstructions():
        if b.getTechLayer() == layer and not touches(rect(b), metal):
            dropped += 1
            continue
        kept += b.getTechLayer() == layer
        odb.dbBox_create(new, b.getTechLayer(), *rect(b))
    new.setFrozen()
    if master.staCell() is not None:
        new.staSetCell(master.staCell())
    print(f"[INFO] {master.getName()}: {dropped} {layer.getName()} obstructions without GDS metal dropped, {kept} kept")
    return new


copies = {}
for inst in db.getChip().getBlock().getInsts():
    name = inst.getMaster().getName()
    if name not in spec["metal"]:
        continue
    if name not in copies:
        copies[name] = copy_master(inst.getMaster(), [[v * scale for v in m] for m in spec["metal"][name]])
    if not inst.swapMaster(copies[name]):
        sys.exit(f"swapMaster failed for {inst.getName()}")
    print(f"[INFO] {inst.getName()}: checked against the GDS metal")
if set(copies) != set(spec["metal"]):
    sys.exit(f"macros without an instance: {sorted(set(spec['metal']) - set(copies))}")
odb.write_db(db, dst)
