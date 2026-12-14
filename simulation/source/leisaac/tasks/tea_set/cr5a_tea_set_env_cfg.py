"""GDCC 2: place four upright cups on the tea tray."""
import torch

from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass

from leisaac.tasks.pick_orange.cr5a_pick_orange_env_cfg import (
    CR5AActionsCfg,
    CR5APickOrangeEnvCfg,
    CR5APickOrangeSceneCfg,
    ObservationsCfg as CR5AObservationsCfg,
)
from leisaac.tasks.template import SingleArmTaskEnvCfg, SingleArmTerminationsCfg
from leisaac.utils.constant import ASSETS_ROOT
from leisaac.utils.general_assets import parse_usd_and_create_subassets

SCENE_PATH = str(Path(ASSETS_ROOT) / "scenes" / "tea_set" / "cr5a_table.usda")
CUPS = ("cup_1", "cup_2", "cup_3", "cup_4")
OBJECTS = (*CUPS, "lid", "body", "tweezers", "teaknife", "bigcup", "toolholder",
           "teaholder", "teapet", "teatable")


def on_tray(env, cup):
    obj = env.scene[cup].data
    d = obj.root_pos_w - env.scene["teatable"].data.root_pos_w
    q = obj.root_quat_w
    return (
        (d[:, 0].abs() < 0.292)
        & (d[:, 1].abs() < 0.132)
        & (d[:, 2] > 0.023)
        & (d[:, 2] < 0.044)
        & (1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2) > 0.97)
        & (obj.root_lin_vel_w.norm(dim=-1) < 0.03)
        & (obj.root_ang_vel_w.norm(dim=-1) < 0.5)
    )


def arranged(env):
    return torch.stack([on_tray(env, cup) for cup in CUPS]).all(dim=0)


@configclass
class CR5ATeaSetSceneCfg(CR5APickOrangeSceneCfg):
    scene: AssetBaseCfg = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Scene",
        spawn=sim_utils.UsdFileCfg(usd_path=SCENE_PATH),
    )


@configclass
class ObservationsCfg(CR5AObservationsCfg):
    @configclass
    class SubtaskCfg(ObsGroup):
        placed_1 = ObsTerm(func=on_tray, params={"cup": "cup_1"})
        placed_2 = ObsTerm(func=on_tray, params={"cup": "cup_2"})
        placed_3 = ObsTerm(func=on_tray, params={"cup": "cup_3"})
        placed_4 = ObsTerm(func=on_tray, params={"cup": "cup_4"})

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = False

    subtask_terms: SubtaskCfg = SubtaskCfg()


@configclass
class TerminationsCfg(SingleArmTerminationsCfg):
    success = DoneTerm(func=arranged)


@configclass
class CR5ATeaSetEnvCfg(SingleArmTaskEnvCfg):
    scene: CR5ATeaSetSceneCfg = CR5ATeaSetSceneCfg(env_spacing=8.0)
    actions: CR5AActionsCfg = CR5AActionsCfg()
    observations: ObservationsCfg = ObservationsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    dynamic_reset_gripper_effort_limit: bool = False

    def __post_init__(self):
        super().__post_init__()
        self.rerender_on_reset = True
        self.sim.dt = 1.0 / 120.0
        self.sim.physx.enable_ccd = True
        self.scene.robot.init_state.pos = (0.60, -0.95, 0.10)
        self.scene.robot.init_state.rot = (1.0, 0.0, 0.0, 0.0)
        # The scene layer already stores world-space poses for spawn and reset.
        parse_usd_and_create_subassets(
            SCENE_PATH, self, specific_name_list=list(OBJECTS)
        )
        self.viewer.eye = (1.7, -2.1, 2.0)
        self.viewer.lookat = (0.6, -0.35, 0.9)

    use_teleop_device = CR5APickOrangeEnvCfg.use_teleop_device
    preprocess_device_action = CR5APickOrangeEnvCfg.preprocess_device_action
