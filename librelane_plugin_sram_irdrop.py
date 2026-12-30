# SPDX-License-Identifier: Apache-2.0
"""IR-drop report that judges the SRAM macros by the metal in their GDS.

The LEF of the IHP SRAM macros has a Metal4 obstruction band between the VDD!
and VDDARRAY! columns. The GDS has no Metal4 there, and the VPWR stripes have to
cross the band. OpenROAD 26.4 (LibreLane 3.1.0) reports each crossing as a short
(PSM-0043) and stops with PSM-0069. See
https://github.com/TinyTapeout/ttihp-cmos5l-sram-example/issues/4
The master-copy approach follows the workaround posted in issue 3 there.

This step replaces OpenROAD.IRDropReport. It makes a scratch copy of the layout
database in which the macros lose exactly those Metal4 obstructions that touch no
Metal4 in the macro GDS, and runs the stock report on the copy. The step has no
layout output, so the flow, the GDS, LVS and precheck keep the PDK views. A real
short or an unconnected shape still fails the report.
"""
import json
import os

from librelane.common import Path
from librelane.state import DesignFormat, State
from librelane.steps import Step
from librelane.steps.openroad import IRDropReport

HERE = os.path.dirname(os.path.abspath(__file__))
LAYER, GDS_LAYER = "Metal4", 50


def gds_metal(gds, cell):
    """Boxes [x0, y0, x1, y1] in nm that cover all GDS_LAYER shapes of the macro."""
    import klayout.db as kdb

    ly = kdb.Layout()
    ly.read(gds)
    metal = kdb.Region()
    for info in ly.layer_infos():
        if info.layer == GDS_LAYER:
            metal.insert(kdb.Region(ly.cell(cell).begin_shapes_rec(ly.layer(info))))
    metal = metal.merged().transformed(kdb.ICplxTrans(ly.dbu * 1000))
    boxes = [p.bbox() for p in metal.decompose_trapezoids_to_region().each()]
    return [[b.left, b.bottom, b.right, b.top] for b in boxes]


@Step.factory.register()
class SramIRDropReport(IRDropReport):
    id = "Project.SramIRDropReport"
    name = "IR Drop Report (SRAM metal from GDS)"

    def run(self, state_in, **kwargs):
        metal = {name: gds_metal(str(m.gds[0]), name) for name, m in (self.config["MACROS"] or {}).items()}
        boxes = os.path.join(self.step_dir, "macro_metal.json")
        with open(boxes, "w") as f:
            json.dump({"layer": LAYER, "metal": metal}, f)
        scratch = os.path.join(self.step_dir, "psm_scratch.odb")
        self.run_subprocess(
            [*self.get_python_launch_info().args, os.path.join(HERE, "odb_sram_obs.py"),
             str(state_in[DesignFormat.ODB]), boxes, scratch],
            log_to=os.path.join(self.step_dir, "sram_obs.log"),
        )
        result = super().run(State(state_in, overrides={DesignFormat.ODB: Path(scratch)}), **kwargs)
        os.remove(scratch)
        return result
