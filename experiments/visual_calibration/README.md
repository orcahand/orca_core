# Camera rig (visual calibration)

The camera rig measures a hand's joint angles from photos while the hand turns on a plate. A
Raspberry Pi drives the rig (turntable, cameras, the hand) and runs its console; the photos of
each hand run are solved on the assemblers' Macs by the solve worker, which sends the results back
to the Pi.

| Path | What it is |
| --- | --- |
| `visual_calibration/` | The rig: cameras, turntable, calibration object, rig config, and the hand model (`hand_description/`, a pinned copy of [orcahand_description](https://github.com/orcahand/orcahand_description), MIT; `SOURCE.yaml` names the commit). |
| `hand_study/` | The hand runs: plans, photo solves (BiRefNet masks and the model fit), scoring, and remote solving (`remote.py` on the Pi, `remote_worker.py` on the Mac). |
| `rigs/v1/` | The rig design's tracked config. A rig's own files live in `$ORCA_HOME/rigs/<rig id>/`. |
| `pi/` | Putting this code on the rig's Pi (`deploy.sh`, `install.sh`) and what runs there (`orca-rig-console`, `rig-remote`, `ship-check`, `rig.env`). |
| `orca-rig-worker` | The Mac's solve worker. |
| `setup_rig.sh`, `rig-console.sh` | A Mac that drives a rig itself (needs orca_ui). |

## The solve worker on an assembler's Mac

The worker solves only runs the Pi took with the same code: this checkout must be clean and at
the commit the Pi runs (its `~/rig/DEPLOYED`). The tag the Pi runs is announced with each update.

You need:

- a Mac with Apple Silicon and macOS 14 or later (torch 2.15.0 has macOS wheels for arm64 only);
- about 2 GB for the environment and the mask model, plus room for the photos: the worker keeps
  every run's photos in `~/orca_rig_worker/` and takes no new ones below 5 GB free;
- 16 GB of memory for the default 2 solve lanes (8 GB: use `--lanes 1`);
- the same network as the Pi, and your SSH public key on the Pi (ask the rig's owner to add it).

1. Tools: `xcode-select --install` (git), then uv:
   `curl -LsSf https://astral.sh/uv/install.sh | sh` (or `brew install uv`). ssh and rsync come
   with macOS.
2. The code, at the tag the Pi runs:

   ```bash
   git clone --branch rig-assembler-1.1 --depth 1 https://github.com/orcahand/orca_core.git ~/orca-rig/orca_core
   cd ~/orca-rig/orca_core
   ```

3. The Python environment, with the packages the rig runs with (this rebuilds `.venv` from scratch
   each time):

   ```bash
   rm -rf .venv && uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python \
       torch==2.15.0 torchvision==0.29.2 -r experiments/visual_calibration/pi/requirements-pi.txt
   ```

4. The mask model's weights, once (about 450 MB, a pinned revision):

   ```bash
   (cd experiments/visual_calibration && PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:../.. ../../.venv/bin/python -c \
       'import numpy as np; from hand_study.segment import BiRefNet; s = BiRefNet(); s.prob(np.zeros((64, 64, 3), np.uint8)); print("BiRefNet ok on", s.dev)')
   ```

5. SSH, once: `ssh orca@orca-pi.local true`. Accept the Pi's host key; it must then return without
   asking for a password (the worker runs ssh in batch mode).
6. Same code as the Pi: `ssh orca@orca-pi.local 'cat ~/rig/DEPLOYED'` shows `ORCA_RIG_CODE`; it must
   equal `git rev-parse HEAD`, and `git status --short` must print nothing.
7. Start the worker:

   ```bash
   experiments/visual_calibration/orca-rig-worker --pi orca-pi.local
   ```

   It runs with this checkout's `.venv` (step 3) and the hand model this code ships, as the Pi does.
   It prints its code and hand model commits and `preflight: ok`; the Pi's console then shows the
   Mac as connected. Keep the Mac on its power adapter with the lid open: the worker keeps it
   awake, but on battery or with the lid closed it can still sleep. Ctrl+C stops it; started
   again, it carries on where it stopped.
   If `orca-pi.local` does not resolve, use the Pi's address and keep the same host key and mirror:
   `--pi orca@<address> --ssh "ssh -o HostKeyAlias=orca-pi.local" --mirror ~/orca_rig_worker/orca-pi.local`.

When the Pi is updated to a new tag: stop the worker, then
`git fetch --depth 1 origin tag <new tag> && git switch --detach <new tag>`, repeat step 3 (it
rebuilds the venv), and start it again.

## The shipping check

After a hand's measuring run, from the Mac: `ssh orca@orca-pi.local '~/rig/bin/ship-check'`. It asks
the Pi's console about the hand on it (it writes nothing) and prints SHIPPING READY, or NOT READY with
what is missing and what to do.
