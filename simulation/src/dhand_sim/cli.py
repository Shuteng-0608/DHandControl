"""Run the analytical MuJoCo hand viewer or validate inputs headlessly."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
import mujoco

from . import __version__
from .camera import set_hand_camera
from .control import CommandState, slider_fields
from .paths import model_path, reference_path, default_input_path, default_input_template


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input',type=Path,help='Live input JSON; defaults to this project config for the selected mode')
    parser.add_argument('--model',type=Path,help='Override the MuJoCo XML model')
    parser.add_argument('--reference',type=Path,help='Override the kinematic reference JSON')
    parser.add_argument('--version',action='version',version=__version__)
    parser.add_argument('--headless',action='store_true',help='Validate one command and print all joint angles')
    parser.add_argument('--palm-input',choices=['angles','workspace'],default='angles',
                        help='closing_only: motor angles in degrees, or inward (grasp,thumb,lateral) u1/2/3 in [0,1]')
    parser.add_argument('--workspace-branch',choices=['plus_acos'],default='plus_acos',
                        help='Compatibility option: closing_only fixes plus_acos in both input modes')
    args=parser.parse_args(argv)
    selected_model=(args.model or model_path()).expanduser().resolve()
    selected_reference=(args.reference or reference_path()).expanduser().resolve()
    args.input=(args.input or default_input_path(args.palm_input)).expanduser().resolve()
    report=json.loads(selected_reference.read_text())
    model=mujoco.MjModel.from_xml_path(str(selected_model))
    data=mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model,data,0)
    if not args.input.exists():
        args.input.parent.mkdir(parents=True,exist_ok=True)
        args.input.write_text(default_input_template(args.palm_input).read_text())
    state=CommandState(model,report,args.palm_input,args.workspace_branch)
    content=args.input.read_text()
    try:
        state.accept(json.loads(content))
    except (ValueError,TypeError,KeyError) as error:
        if args.headless:
            print(json.dumps({'valid':False,'workspace_profile':'closing_only',
                              'workspace_branch':'plus_acos','error':str(error)},ensure_ascii=False))
            return 2
        print('Rejected initial command; holding the flat reference:',error)
    # Analytical viewer inputs are source degrees or workspace coordinates.
    # The saved physics model always retains radian joint-side controls.
    for i in range(model.nu):
        _,_,lo,hi=slider_fields(args.palm_input)[model.actuator(i).name]
        model.actuator_ctrlrange[i]=[lo,hi]
    data.ctrl[:]=state.controls
    data.qpos[:]=state.q;mujoco.mj_forward(model,data)
    if args.headless:
        values={model.joint(i).name:float(np.rad2deg(data.qpos[model.jnt_qposadr[i]])) for i in range(model.njnt)}
        print(json.dumps({'valid':True,'model':str(selected_model),'input':str(args.input),
                          'reference':str(selected_reference),'palm_input_space':args.palm_input,
                          'workspace_profile':'closing_only','workspace_branch':args.workspace_branch,
                          'thumb_root_zero_source_deg':report['coordinate_reference']['thumb_root_zero_source_deg'],
                          'available_palm_branches':state.branches,'model_joint_degrees':values},indent=2))
        return
    from mujoco import viewer as mv
    print('Analytical pose mode. closing_only / plus_acos. Palm input:',args.palm_input)
    if args.palm_input=='workspace':
        print('Palm Control: palm_drive6=u1, palm_drive2=u2, palm_drive1=u3; branch:',args.workspace_branch)
    print('Edit and save',args.input,'to update the same model. Slider changes do not write the file.')
    with mv.launch_passive(model,data) as view:
        set_hand_camera(view.cam)
        print('MuJoCo viewer opened. Control panel is ready.')
        while view.is_running():
            try:
                current=args.input.read_text()
                if current != content:
                    content=current
                    state.accept(json.loads(content))
                    print('Accepted command; closing_only / plus_acos')
            except (ValueError,TypeError,KeyError,OSError) as error:
                print('Rejected command; holding previous pose:',error)
            # Sync receives native Control edits from the viewer thread.
            with view.lock():
                data.qpos[:]=state.q;data.ctrl[:]=state.controls
                data.qvel[:]=0;mujoco.mj_forward(model,data)
            view.sync()
            proposed_controls=data.ctrl.copy()
            if not np.array_equal(proposed_controls,state.controls):
                try:
                    state.accept_controls(proposed_controls)
                    print('Accepted Control input; closing_only / plus_acos')
                except (ValueError,TypeError,KeyError) as error:
                    print('Rejected Control input; holding previous pose:',error)
                with view.lock():
                    data.qpos[:]=state.q;data.ctrl[:]=state.controls
                    data.qvel[:]=0;mujoco.mj_forward(model,data)
            time.sleep(.03)

    return 0
