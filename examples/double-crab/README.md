# Replay the Double Crab take

Two Jumper models share a rigid dorsal cover, one free base and 44 actuated joints. This example drives the joints from the commands used for the studio clip. MuJoCo computes motion and ground contacts at 1 kHz, with gravity and the speed- and heat-dependent torque limit applied at every step. Blender used the measured body poses for the clip. [Watch the sequence](../../docs/skins/double-crab.md)

Follow the [installation and pinned model checkout](../../README.md#reproduce-the-jump), then run this command from the repository root.

```sh
python examples/double-crab/replay_twins.py --model ../jumper-model/assets/jumper/jumper.xml
```

The headless replay prints five measured stages and the number of MuJoCo warnings. Walking distances are projected onto the walking robot’s starting heading. Positive pitch denotes a forward roll and negative pitch a backward roll, measured relative to the robot starting that manoeuvre.

| Stage in the clip | Reference measurement |
| --- | ---: |
| Teal walks | 0.597 m |
| Forward roll onto coral | +177.4° |
| Coral walks | 0.584 m |
| Backward roll onto teal | −180.2° |
| Teal walks again | 0.422 m |

The recorded take is seed 3051 and lasts 13.65 simulated seconds with zero warnings. During development the controller also completed all five stages in 20 of 20 separate starts, varying initial pose, floor friction and available motor torque. The included replay reproduces the filmed take. The CSV gives the measurements from the separate controller trials. [Results for seeds 3101–3120](trials.csv)

## Files

- `commands.npz` holds the initial joint and base positions, motor temperatures expressed as normalized heat, and 44 joint targets every 10 ms. `take.json` records joint order, floor friction, torque availability and stage boundaries.
- `fixture.xml` adds the floor, lights, collar inertia and 16 convex collision sectors. `collar.stl.gz` supplies the visual mesh of the connecting band. The program loads both robots from the upstream model specified in the installation instructions.
- `double-crab-coupler-mm.stl.gz` is the complete digital cover, including both lid interfaces. Decompress it before importing the STL and select millimetres in your CAD tool. The assembly was evaluated in simulation. Fastener retention and impact loads on physical hardware need separate testing.

[Robot credits and license notices](../../THIRD_PARTY.md)
