# MuJoCo model of the FR3

| File | Content |
| --- | --- |
| `arm.xml` | one arm with its hand, without any arm name |
| `scene.xml` | one FR3 called `fr3` |
| `dual_scene.xml` | two FR3 called `mj_left` and `mj_right` |
| `../common/hand` | the Franka Hand, the same one as in the model of the Panda |

## Adding arms
A scene adds an arm with these lines. The prefix is the `arm_id` followed by `_`, and `pos` and `quat` are the pose of its base:
``` xml
<asset>
  <model name="arm" file="arm.xml"/>
</asset>
<worldbody>
  <frame pos="0 0.26 0" quat="1 0 0 0">
    <attach model="arm" body="link0" prefix="mj_left_"/>
  </frame>
</worldbody>
```

## Other end effectors
Replace the two includes of the hand in `arm.xml`. `franka_hardware` needs a site called `ee_site` at the tool center point. If there are no fingers, also set `load_gripper = False` in the launch file and save the scene as `scene_ng.xml` or `dual_scene_ng.xml`.

## Origin
The arm comes from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_fr3) (`franka_fr3`, version of 2026-11-02, Apache License 2.0, see [LICENSE](LICENSE)). Its armature, damping and friction were identified on a robot in torque control. Changes:
- removed the prefix `fr3_` from all names, since the scenes add it
- added gravity compensation, the sites of the joints and the flange, the hand, and the actuators for torque, position and velocity control
- moved the visual meshes to geom group 1, which the viewer of `mujoco_ros_pkgs` shows by default
