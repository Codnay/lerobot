#!/usr/bin/env python

import types


def test_bi_so101_leader_prefixes_actions(monkeypatch):
    import lerobot.teleoperators.bi_so101_leader.bi_so101_leader as bi_mod
    from lerobot.teleoperators import make_teleoperator_from_config

    class DummySO101Leader:
        def __init__(self, config):
            self.config = config
            self.bus = types.SimpleNamespace(
                motors={
                    "shoulder_pan": object(),
                    "shoulder_lift": object(),
                    "elbow_flex": object(),
                    "wrist_flex": object(),
                    "wrist_roll": object(),
                    "gripper": object(),
                }
            )

        @property
        def is_connected(self):
            return True

        @property
        def is_calibrated(self):
            return True

        def connect(self, calibrate=True):
            return None

        def disconnect(self):
            return None

        def configure(self):
            return None

        def calibrate(self):
            return None

        def setup_motors(self):
            return None

        def get_action(self):
            # Return unprefixed action keys like a real SO101Leader.
            return {"shoulder_pan.pos": 1.0, "gripper.pos": 42.0}

        def send_feedback(self, feedback):
            return None

    monkeypatch.setattr(bi_mod, "SO101Leader", DummySO101Leader)

    cfg = bi_mod.BiSO101LeaderConfig(id="leader", left_arm_port="L", right_arm_port="R")
    teleop = bi_mod.BiSO101Leader(cfg)

    action = teleop.get_action()
    assert action["left_shoulder_pan.pos"] == 1.0
    assert action["left_gripper.pos"] == 42.0
    assert action["right_shoulder_pan.pos"] == 1.0
    assert action["right_gripper.pos"] == 42.0

    features = teleop.action_features
    assert "left_shoulder_pan.pos" in features
    assert "right_gripper.pos" in features

    # Factory wiring
    teleop2 = make_teleoperator_from_config(cfg)
    assert isinstance(teleop2, bi_mod.BiSO101Leader)
