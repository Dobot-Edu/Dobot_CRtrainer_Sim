"""Task 1: sort Nova housings by quality."""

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

SCENE_PATH = str(Path(ASSETS_ROOT) / "scenes" / "sort_parts" / "cr5a_table.usda")
BAD = "KLT_bad"
GOOD = "KLT_good"
TARGETS = {
    f"Nova_{joint}_{quality}_split": target
    for joint in ("J1", "J4", "J5")
    for quality, target in (("good", GOOD), ("bigbad", BAD))
}


def in_bin(env, part):
    # Both bins are kinematic and aligned with the world axes.
    obj = env.scene[part].data
    delta = obj.root_pos_w - env.scene[TARGETS[part]].data.root_pos_w
    return (
        (delta[:, 0].abs() < 0.108)
        & (delta[:, 1].abs() < 0.058)
        & (delta[:, 2] > -0.061)
        & (delta[:, 2] < 0.043)
        & (obj.root_lin_vel_w.norm(dim=-1) < 0.08)
    )


def sorted_all(env):
    result = in_bin(env, next(iter(TARGETS)))
    for name in list(TARGETS)[1:]:
        result = result & in_bin(env, name)
    return result


@configclass
class CR5ASortPartsSceneCfg(CR5APickOrangeSceneCfg):
    scene: AssetBaseCfg = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Scene",
        spawn=sim_utils.UsdFileCfg(usd_path=SCENE_PATH),
    )


@configclass
class ObservationsCfg(CR5AObservationsCfg):
    @configclass
    class SubtaskCfg(ObsGroup):
        j1_good = ObsTerm(func=in_bin, params={"part": "Nova_J1_good_split"})
        j1_bigbad = ObsTerm(func=in_bin, params={"part": "Nova_J1_bigbad_split"})
        j4_good = ObsTerm(func=in_bin, params={"part": "Nova_J4_good_split"})
        j4_bigbad = ObsTerm(func=in_bin, params={"part": "Nova_J4_bigbad_split"})
        j5_good = ObsTerm(func=in_bin, params={"part": "Nova_J5_good_split"})
        j5_bigbad = ObsTerm(func=in_bin, params={"part": "Nova_J5_bigbad_split"})

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = False

    subtask_terms: SubtaskCfg = SubtaskCfg()


@configclass
class TerminationsCfg(SingleArmTerminationsCfg):
    success = DoneTerm(func=sorted_all)


@configclass
class CR5ASortPartsEnvCfg(SingleArmTaskEnvCfg):
    scene: CR5ASortPartsSceneCfg = CR5ASortPartsSceneCfg(env_spacing=8.0)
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
            SCENE_PATH, self, specific_name_list=[*TARGETS, BAD, GOOD]
        )
        self.viewer.eye = (1.7, -2.1, 2.0)
        self.viewer.lookat = (0.6, -0.35, 0.9)

    use_teleop_device = CR5APickOrangeEnvCfg.use_teleop_device
    preprocess_device_action = CR5APickOrangeEnvCfg.preprocess_device_action
