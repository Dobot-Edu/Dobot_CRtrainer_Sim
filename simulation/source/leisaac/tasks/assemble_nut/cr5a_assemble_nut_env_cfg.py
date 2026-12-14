"""GDCC 1: seat one nut on each of three smooth posts."""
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

SCENE_PATH = str(Path(ASSETS_ROOT) / "scenes" / "assemble_nut" / "normalized.usda")
NUTS = ("factory_nut_loose", "factory_nut_loose_01", "factory_nut_loose_02")
def fixture_targets():
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.Open(SCENE_PATH)
    fixture = stage.GetPrimAtPath("/World/bearingset/bearingset")
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy"])
    top = cache.ComputeWorldBound(fixture.GetChild("Cube")).ComputeAlignedRange().GetMax()[2]
    targets = []
    for name in ("Cylinder2", "Cylinder1", "Cylinder3"):
        center = cache.ComputeWorldBound(fixture.GetChild(name)).ComputeAlignedRange().GetMidpoint()
        targets.append((center[0], center[1], top + 0.0195))
    return tuple(targets)


TARGETS = fixture_targets()


def seated(env, post):
    base = env.scene.env_origins + env.scene.env_origins.new_tensor(TARGETS[post])
    hits = []
    for name in NUTS:
        nut = env.scene[name].data
        d = nut.root_pos_w - base
        radius_sq = d[:, 0] ** 2 + d[:, 1] ** 2
        q = nut.root_quat_w
        upright = (1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2)).abs() > 0.98
        hits.append(
            (radius_sq < 0.006 ** 2)
            & (d[:, 2].abs() < 0.006)
            & upright
            & (nut.root_lin_vel_w.norm(dim=-1) < 0.03)
            & (nut.root_ang_vel_w.norm(dim=-1) < 0.5)
        )
    return torch.stack(hits).any(dim=0)


def assembled(env):
    return seated(env, 0) & seated(env, 1) & seated(env, 2)


@configclass
class CR5AAssembleNutSceneCfg(CR5APickOrangeSceneCfg):
    scene: AssetBaseCfg = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Scene",
        spawn=sim_utils.UsdFileCfg(usd_path=SCENE_PATH),
    )


@configclass
class ObservationsCfg(CR5AObservationsCfg):
    @configclass
    class SubtaskCfg(ObsGroup):
        left = ObsTerm(func=seated, params={"post": 0})
        middle = ObsTerm(func=seated, params={"post": 1})
        right = ObsTerm(func=seated, params={"post": 2})

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = False

    subtask_terms: SubtaskCfg = SubtaskCfg()


@configclass
class TerminationsCfg(SingleArmTerminationsCfg):
    success = DoneTerm(func=assembled)


@configclass
class CR5AAssembleNutEnvCfg(SingleArmTaskEnvCfg):
    scene: CR5AAssembleNutSceneCfg = CR5AAssembleNutSceneCfg(env_spacing=8.0)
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
            SCENE_PATH, self, specific_name_list=list(NUTS)
        )
        self.viewer.eye = (1.7, -2.1, 2.0)
        self.viewer.lookat = (0.6, -0.35, 0.9)

    use_teleop_device = CR5APickOrangeEnvCfg.use_teleop_device
    preprocess_device_action = CR5APickOrangeEnvCfg.preprocess_device_action
