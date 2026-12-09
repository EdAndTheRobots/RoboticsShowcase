# Reachy 2 description (third-party)

The URDF and meshes in this folder come from Pollen Robotics' open-source Reachy 2
packages and are licensed under the **Apache License 2.0** (see `LICENSE` here).

| Package | Repository | Commit |
| --- | --- | --- |
| `reachy_description`, `dynamixel_description` | [pollen-robotics/reachy2_core](https://github.com/pollen-robotics/reachy2_core) | `b7000c1` |
| `orbita2d_description` | [pollen-robotics/orbita2d_control](https://github.com/pollen-robotics/orbita2d_control) | `dc54f7e` |
| `orbita3d_description` | [pollen-robotics/orbita3d_control](https://github.com/pollen-robotics/orbita3d_control) | `9e547d6` |
| `zuuu_description` | [pollen-robotics/mobile_base](https://github.com/pollen-robotics/mobile_base) | `0efd1e0` |
| `pollen_generic_description` | [pollen-robotics/ros2_pollen_toolbox](https://github.com/pollen-robotics/ros2_pollen_toolbox) | `ee95966` |

**Changes from upstream:** `reachy2.urdf` is generated, not hand-edited. The xacro was
expanded with `robot_model:=dvt robot_config:=full_kit use_fake_hardware:=true`, and mesh
paths were rewritten from absolute container paths to `package://` URIs. Only the meshes
the URDF references were copied. Regenerate everything with:

```bash
tools/robots/fetch_reachy2.sh
```

`Reachy2.prefab` and the `Generated/` folder are built from the URDF by
`Robotics Showcase → Import Reachy 2` in the Unity editor.
