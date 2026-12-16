# Repository setup notes — review before first publication

## Existing local repository state

The developer reported:

- Root: `~/projects/visual-odometry`
- Branch: `main`
- No commits yet.
- No configured Git remote.
- Existing project source and documentation currently untracked.
- Git status showed `.gitignore`, `README.md`, all project directories, multiple NPY/NPZ artifacts and `ros2_ws/`.

## Proposed remote

- Organization: `auvsociety`
- Proposed repository name: `auv-visual-odometry`
- Proposed URL: `https://github.com/auvsociety/auv-visual-odometry`
- Suggested visibility: Public, because the stated goal is for other people and LLMs to be able to read/clone the source. Confirm AUV Society policy before selecting Public.
- Create an empty repository: do not initialize another README, `.gitignore` or license, because the local repository already contains these.

## Include and exclude policy

Include all source scripts and project documentation across `camera/`, `features/`, `motion/`, `odometry/`, `evaluation/`, `visualization/`, `tests/`, and `ros2_ws/src/oakd_vo/`. Do not omit folders merely because they contain historical or experimental scripts; describe their purpose and status in `docs/script_catalog.md`.

Do not commit generated directories (`ros2_ws/build/`, `ros2_ws/install/`, `ros2_ws/log/`), Python caches, `.pyc`, local environments, credentials or WSL/Windows `Zone.Identifier` and metadata sidecars.

Do not commit raw KITTI image files or the laptop video by default. The local KITTI folder is about 25 MB and the laptop video about 72 MB. Check redistribution rights and club policy first. Consider retaining small experiment result artifacts only after measuring their sizes and confirming the scripts/metrics they correspond to.

Keep the original `README.md` and `.gitignore` as the starting points. Review and merge improvements rather than blindly overwriting either file.

## First-push workflow after creating the empty organization repository

Review ignore rules and staged files before committing:

```bash
cd ~/projects/visual-odometry
git status --short
cat .gitignore
find . -type f -size +20M -not -path './.git/*' -print
```

After finalizing `.gitignore` and documentation, stage the curated tree and inspect:

```bash
git add .
git status --short
git diff --cached --stat
git diff --cached --name-only
```

Only after reviewing the staged file list:

```bash
git commit -m "Initial AUV Society Visual Odometry project"
git remote add origin https://github.com/auvsociety/auv-visual-odometry.git
git push -u origin main
```

If a remote already exists by then, inspect it and do not add a duplicate. If GitHub reports permission denied, ask an AUV Society organization owner/admin to grant organization membership/repository-creation rights or create the repository and grant push access. Do not push to a personal account as a substitute for the requested organization repository.
