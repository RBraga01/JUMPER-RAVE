# JUMPER RAVE

One toy. Infinite characters.

A six-legged robot takes a tumble, gets back on the beat and joins 99 other Jumpers on the dance floor. The film stages recorded motion in Blender. You can replay the lead dancer’s final jump in MuJoCo.

[![Jumper jumps, lands on the stage and takes a bow with both claws open](docs/media/encore.avif)](https://youtu.be/J_yQRcbueYU)

[Watch the full film on YouTube](https://youtu.be/J_yQRcbueYU) · [Explore the 20 skins and the Double Crab bonus in 360°](docs/SKINS.md)

[Download the 20 simulator skins (28.55 MB)](https://github.com/RBraga01/JUMPER-RAVE/releases/download/skins-v2.0.0/JUMPER-20-skins-v2.tar.xz). The pack contains 19 custom designs and the Double Crab coupling shell. Each design page shows the model rendered in MuJoCo alongside its studio artwork.

The film featured 16 skins. [Luxury Noir](docs/skins/luxury-noir.md), [Fire Horse](docs/skins/fire-horse.md), [Rust Bucket](docs/skins/rust-bucket.md) and [Squishy](docs/skins/squishy.md) joined the collection afterwards. Select any portrait in the gallery to see the shell, legs and claws from every angle.

**Double Crab** is a bonus design for two Jumpers. A shared dorsal cover lets one walk, roll the pair onto its twin and take over again after a backward roll. [Watch the Twins clip and replay it in MuJoCo](docs/skins/double-crab.md)

![Native MuJoCo view of Jumper airborne, with all six limbs clear of the stage and its shadow below](docs/media/mujoco-apex.jpg)

## Reproduce the jump

Use Python 3.12 and Git. Create and activate a virtual environment, then install the replay. The model is loaded from a separate checkout of KingKong Robotics’ repository.

```sh
git clone https://github.com/RBraga01/JUMPER-RAVE.git
cd JUMPER-RAVE
python -m venv .venv
```

In PowerShell run `.\.venv\Scripts\Activate.ps1`. On macOS or Linux run `. .venv/bin/activate`. Then run the following from the repository root.

```sh
python -m pip install .
git clone --filter=blob:none --no-checkout https://github.com/KingKongRobotics/jumper.git ../jumper-model
git -C ../jumper-model sparse-checkout init --cone
git -C ../jumper-model sparse-checkout set assets/jumper
git -C ../jumper-model checkout --detach 198686eac0d188815d0943e9fee50de415edc80a
jumper-rave --model ../jumper-model/assets/jumper/jumper.xml
```

Add `--image jump.jpg` to save a view of the apex using an OpenGL context. The numerical replay runs headless on CPU.

## What the replay measures

| Measurement | Reference take |
| --- | ---: |
| Simulated interval | 2.240 s |
| Longest uninterrupted flight | 0.339 s |
| Centre-of-mass rise from lift-off | 0.114 m |
| Limb groups loaded on the top deck at the end | 6 |
| MuJoCo warnings | 0 |

Flight begins when summed normal contact force on the stage drops below 0.025 N. A limb qualifies as loaded on landing when one of its top-deck contacts exceeds 0.1 N. The screenshot uses the standard robot mesh. The simulated costume has its own solid collision hull and mass.

## How it works

- [Take data](src/jumper_rave/data) contains the initial simulator state, motor heat, stage geometry and 448 commands for 22 named joints.
- [Replay](src/jumper_rave/replay.py) checks the model revision by its XML digest, updates joint targets at 200 Hz and integrates a free base, contacts and speed- and heat-limited motors at 1 kHz.
- [Checks](tests/test_replay.py) cover the motor limits, command order, model identity and landing. With the package installed, run `python -m unittest discover -s tests -v`. Set `JUMPER_MODEL` to the downloaded XML to include the physics regression.

The arena shot uses 100 staged instances of recorded motion. The executable reproduces one lead dancer’s jump. The crowd, camera, lighting and bow appear in the film render.

## Credits

Film and replay by RBraga01. Original Jumper robot by KingKong Robotics. The original replay code is available under the MIT License. [License](LICENSE) · [Robot and music credits](THIRD_PARTY.md)
