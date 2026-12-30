# Retained third-party material and provenance review

This inventory supplements existing notices; it does not replace licenses or claim company ownership of third-party material.

| Material | Existing notice / observed dependency |
| --- | --- |
| VisionProTeleop upstream software and previously MIT-licensed material | [Exact original MIT text](LICENSES/MIT-VisionProTeleop.txt), Copyright (c) 2024 Younghyo Park; upstream: https://github.com/Improbable-AI/VisionProTeleop |
| `assets/mujoco_demos/aloha/` | Retain its `LICENSE` (Trossen BSD-3-Clause) and original notices; used by legacy demos. |
| `assets/mujoco_demos/scenes/franka_emika_panda/`, `assets/mujoco_demos/shadow_hand/` | Retain each nested Apache-2.0 `LICENSE` and notices; used by legacy examples 09–12, `avp_stream/sim_latency_test.py` and/or `avp_stream/upload_xml.py`. |
| `assets/mujoco_demos/logs/ep0.npz` through `ep7.npz` | Demo 09 reads these via dynamic `ep{ep_idx}.npz` filenames; retained with their upstream provenance. |
| SG100 scanned objects | [Existing per-object attribution](sg100_teleop/assets/rm65_sg100/scanned_objects/THIRD_PARTY.md): CC BY 4.0 meshes/textures; referenced upstream MJCF MIT terms. Three demo scenes reference the retained objects. |
| `Tracking Streamer/OpenCV/opencv2.xcframework` | Required by the Xcode project. Bundled headers contain OpenCV/Intel/Willow Garage/OpenCV Foundation/Itseez copyright and redistribution notices. All are retained. A verbatim example is preserved in [LICENSES/OpenCV-bundled-header-notice.txt](LICENSES/OpenCV-bundled-header-notice.txt). The full framework version, binary build provenance, bundled dependencies and complete binary redistribution notices still need verification; this example is not a complete framework license inventory. |
| `sg100_teleop/assets/RM65-B/`, `sg100_teleop/assets/sg100/` | Their `package.xml` files say `BSD` but leave the maintainer as TODO. Exact owners, applicable BSD text and redistribution permissions require vendor/company verification; no blanket rights are inferred. |
| `sg100_teleop/robot/_sg100_c_wrapper.so`, `.dll` and external SDK dependencies | Retained for function. Linux wrapper needs `libsg100_sdk.so`; no blanket SDK redistribution license is established here. Verify vendor terms and binary provenance. |
| `assets/adapters/*.step`, `assets/isaac_demos/` | Retained. Upstream README documents manual camera-mount CAD use; absence of literal references in the current README does not establish disuse. Isaac assets can have manual/dynamic uses; provenance and removal need confirmation. |

The existing tracked `.venv_usdz/` environment also contains third-party packages and nested notices. All are retained unchanged; this notice claims no ownership and grants no new rights over them. Complete package redistribution provenance remains a review item.

The shared contract on Biyi, `sg100_teleop/data_collection/source_contract.py` (blob `fb8008374ffe88ba68033e3e291831615a5e7614`) also occurs in the MIT/Apache companion repositories. Existing valid licenses remain in force. Other copied/derived code and asset provenance must be reviewed before asserting exclusive rights. No assets or original license files were removed by this documentation update. Deletion would not erase earlier copies or Git history.
