#!/usr/bin/env python


def test_bi_piper_splits_actions_and_prefixes_observations(monkeypatch):
    import lerobot.robots.bi_piper.bi_piper as bi_mod
    from lerobot.robots import make_robot_from_config

    class DummyPiper:
        def __init__(self, config):
            self.config = config
            self.sent_actions = []

        @property
        def is_connected(self):
            return True

        @property
        def is_calibrated(self):
            return True

        @property
        def observation_features(self):
            return {f"joint_{i}.pos": float for i in range(2)}

        def connect(self, calibrate=True):
            return None

        def disconnect(self):
            return None

        def configure(self):
            return None

        def calibrate(self):
            return None

        def get_observation(self):
            return {"joint_0.pos": 0.0, "joint_1.pos": 1.0}

        def send_action(self, action):
            self.sent_actions.append(action)
            return action

    monkeypatch.setattr(bi_mod, "Piper", DummyPiper)

    cfg = bi_mod.BiPiperConfig(id="piper", left_can="can0", right_can="can1", cameras={})
    robot = bi_mod.BiPiper(cfg)

    sent = robot.send_action({"left_shoulder_pan.pos": 1.0, "right_gripper.pos": 50.0})
    assert sent["left_shoulder_pan.pos"] == 1.0
    assert sent["right_gripper.pos"] == 50.0

    assert robot.left_arm.sent_actions[-1] == {"shoulder_pan.pos": 1.0}
    assert robot.right_arm.sent_actions[-1] == {"gripper.pos": 50.0}

    obs = robot.get_observation()
    assert obs["left_joint_0.pos"] == 0.0
    assert obs["right_joint_1.pos"] == 1.0

    # Factory wiring
    robot2 = make_robot_from_config(cfg)
    assert isinstance(robot2, bi_mod.BiPiper)
