# Third-party files

## MuJoCo Menagerie: Universal Robots UR5e

| | |
|---|---|
| Folder | `mujoco_menagerie/universal_robots_ur5e/` |
| Upstream | https://github.com/google-deepmind/mujoco_menagerie |
| Commit | `c78175e250ba36b0c131b8886bdce64eb77bb22a` (2026-12-13, "dyna_taku: use dampratio=1 on arm position actuators (#393)") |
| Licence | BSD-3-Clause, Copyright 2018 ROS Industrial Consortium (`universal_robots_ur5e/LICENSE`) |

Only the `universal_robots_ur5e` folder is vendored, not the whole Menagerie. It holds
`ur5e.xml`, `scene.xml`, `LICENSE`, `README.md`, `CHANGELOG.md` and the 20 `assets/*.obj` meshes.
The preview image `ur5e.png` (2 MB) is left out because nothing uses it.

The files were written byte for byte from the git blobs (`git cat-file -p <commit>:<path>`), so
they keep upstream LF line endings. Do not edit them. Our changes live in
`models/ur5e_torque.xml`.

### How `models/ur5e_torque.xml` is derived

`models/ur5e_torque.xml` is a copy of `ur5e.xml` with four documented changes. The comment at the
top of that file lists them:

1. `meshdir` points at the vendored `assets/` folder.
2. The six position servos are replaced by torque `<motor>` actuators. Each motor's `ctrlrange`
   equals the original actuator's `forcerange`: 150 N m for joints 1-3, 28 N m for joints 4-6.
3. A suction tool body with a `tcp` site is mounted on the flange.
4. The `home` keyframe is removed.

`tests/model/test_model_files.cpp` loads both files and checks that everything else agrees:
body poses, masses and inertias, joint axes and limits, armature, damping, and the number of
geoms per body.

### Updating

1. Clone Menagerie at the new commit.
2. For each file, run `git cat-file -p HEAD:universal_robots_ur5e/<file> > <dest>`.
3. Update the commit above and run `ctest`. `test_model_files` fails if the upstream arm changed
   in a way that `ur5e_torque.xml` does not follow.
