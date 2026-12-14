"""GDCC task 3: sort parcels into fixed domestic and foreign bins."""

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

SCENE_PATH = str(Path(ASSETS_ROOT) / "scenes" / "sort_package" / "cr5a_table.usda")
DOMESTIC = "small_KLT_visual_collision_domestic"
FOREIGN = "small_KLT_visual_collision_foreign"
TARGETS = {"ChinaBox": DOMESTIC, "ChinaBox_01": DOMESTIC, "AmericaBox": FOREIGN, "UKBox": FOREIGN}


def in_bin(env, parcel):
    # Both bins are kinematic and aligned with the world axes.
    obj = env.scene[parcel].data
    delta = obj.root_pos_w - env.scene[TARGETS[parcel]].data.root_pos_w
    return (
        (delta[:, 0].abs() < 0.133)
        & (delta[:, 1].abs() < 0.085)
        & (delta[:, 2] > -0.045)
        & (delta[:, 2] < 0.060)
        & (obj.root_lin_vel_w.norm(dim=-1) < 0.08)
    )


def sorted_all(env):
    return in_bin(env, "ChinaBox") & in_bin(env, "ChinaBox_01") & in_bin(env, "AmericaBox") & in_bin(env, "UKBox")


@configclass
class CR5ASortPackageSceneCfg(CR5APickOrangeSceneCfg):
    scene: AssetBaseCfg = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Scene",
        spawn=sim_utils.UsdFileCfg(usd_path=SCENE_PATH),
    )


@configclass
class ObservationsCfg(CR5AObservationsCfg):
    @configclass
    class SubtaskCfg(ObsGroup):
        china = ObsTerm(func=in_bin, params={"parcel": "ChinaBox"})
        china_second = ObsTerm(func=in_bin, params={"parcel": "ChinaBox_01"})
        america = ObsTerm(func=in_bin, params={"parcel": "AmericaBox"})
        uk = ObsTerm(func=in_bin, params={"parcel": "UKBox"})

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = False

    subtask_terms: SubtaskCfg = SubtaskCfg()


@configclass
class TerminationsCfg(SingleArmTerminationsCfg):
    success = DoneTerm(func=sorted_all)


@configclass
class CR5ASortPackageEnvCfg(SingleArmTaskEnvCfg):
    scene: CR5ASortPackageSceneCfg = CR5ASortPackageSceneCfg(env_spacing=8.0)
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
            SCENE_PATH, self, specific_name_list=[*TARGETS, DOMESTIC, FOREIGN]
        )
        self.viewer.eye = (1.7, -2.1, 2.0)
        self.viewer.lookat = (0.6, -0.35, 0.9)

    use_teleop_device = CR5APickOrangeEnvCfg.use_teleop_device
    preprocess_device_action = CR5APickOrangeEnvCfg.preprocess_device_action
