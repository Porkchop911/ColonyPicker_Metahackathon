# ColonyPicker

[![offline checks](https://github.com/Porkchop911/ColonyPicker_Metahackathon/actions/workflows/checks.yml/badge.svg)](https://github.com/Porkchop911/ColonyPicker_Metahackathon/actions/workflows/checks.yml)

A robot arm with a steel needle that picks microbial colonies off an agar plate on its own. Meta's SAM 3.1 finds the colonies on a live camera image, Muse Spark can check them, and the arm carries each chosen colony to its own well, guided by two cameras.

**[Watch it pick](https://youtu.be/eRZHzc6B9gQ)** · **[Try the offline demo](docs/offline_demo_guide.md)** (no robot, GPU or key needed)

![Muse Spark checks SAM's marks on a plate, strikes the bad ones and picks three colonies](docs/img/critic_demo.gif)

*Offline demo on a saved plate. SAM 3.1 marked 20 spots. Muse Spark struck reflections, bubbles and merged colonies, and picked three clean ones.*

Picking colonies is repetitive hand work in the lab. This project does it with a hobby robot, two webcams and Meta's models. It was built from 26 October to 4 November 2026 for the Meta Global AI Hackathon.

The plates are home-poured flour agar grown from a sourdough starter, so the colonies are whatever grows on it. The rig aims at the larger ones, 2 to 4 mm. Nothing is identified, and the species does not matter here: what is being tested is whether a machine can see a colony and put a needle on it.

## How it works

1. **Detect.** SAM 3.1 finds the dish and every colony on the 4K overhead photo.
2. **Check.** Muse Spark looks at the plate and at each mark, strikes what isn't one clean colony, and refuses plates that can't be picked. Or the operator chooses.
3. **Pick.** The cameras track the needle tip. The arm lines it up over the colony, then goes straight down.
4. **Transfer.** The needle enters the colony's own well, then a disinfectant well for 5 s and a rinse well for 2 s. Then the next colony.

![Side and overhead camera views: robot arm with needle, two agar plates and a 96-well plate](docs/img/rig.jpg)

*The rig, seen by its two cameras: the arm with the needle, two agar plates and the 96-well plate.*

**The models judge, the code moves.** Muse Spark only returns mark numbers, never coordinates or motion. The code rejects a choice too close to the rim or to a neighbour, or one the model hasn't looked at, and caps how often it may send SAM back. Tracking, kinematics and motion are plain OpenCV and NumPy.

| Model | Runs | Job |
|---|---|---|
| SAM 3.1 (`facebook/sam3.1`) | On the PC's GPU (RTX 3090) | Finds the dish and each colony, with a confidence score |
| Muse Spark (`muse-spark-1.3`) | Meta Model API | Critic in a tool-calling loop: strikes bad marks, words its own prompts for SAM, refuses or chooses |

## Results

| Measure | Result |
|---|---|
| Full run | 3 colonies into 3 wells, with disinfecting and rinsing, in about 10 minutes |
| Picks | 8 of 9 colonies transferred one at a time on 2 November, then 3 of 3 in the filmed run |
| Wells | All 5 wells in use were entered in 3 of 3 shuffled passes, checked against the camera frames |
| Critic | Of 14 plate views from the rig it picked on the 5 clean ones and refused the other 9. Simply taking the 3 largest marks would have gone into 7 of those 9 |
| Accuracy | The last drop scatters by 1 to 2 mm. Colonies of 3 to 4 mm are hit, 2 mm colonies only sometimes |

**What is not shown: that anything was transferred.** A pick counts here when the photos show the needle went into the colony and into its well. This repository has no record of growth in a destination well, which is the test the project set itself at the start. Everything above is about aiming, not about microbiology.

The filmed run uses the operator's selection. The critic has run on saved plates, not yet on the arm. Well positions are calibrated to one setup and must be redone if the plate, robot or cameras move. More in the [write-up](docs/colony_demo_writeup_2026-11-04.md).

## Run it

### Offline demo

On Windows, double-click `start_offline_demo.bat`. Elsewhere:

```bash
pip install opencv-python numpy
python tools/offline_page.py                      # the page shown above
python tools/offline_demo.py 1 --replay           # the same in the terminal, plates 1 to 14
MODEL_API_KEY=... python tools/offline_demo.py 1  # live, with a key from dev.meta.ai
```

### SAM 3.1 on your own photo

This needs a GPU and access to the gated `facebook/sam3.1` weights on Hugging Face.

```bash
uv venv .venv --python 3.12
uv pip install --python .venv/Scripts/python.exe torch torchvision --index-url https://download.pytorch.org/whl/cu128
uv pip install --python .venv/Scripts/python.exe -r requirements.txt
hf auth login
.venv/Scripts/python tools/colony_detect.py YOUR_DISH_PHOTO.jpg --out overlay.jpg
```

### The rig

The full demo needs a Hiwonder ROSOrin Pro with a needle on its arm, a 4K overhead webcam, a 1080p side webcam, two Philips Hue lamps, a 96-well plate and 55 mm dishes. Another rig has to be calibrated first: see the [rig setup](docs/RIG.md) and the [camera layout](docs/new_layout_2026-11-04.md). Read the safety rules in [`CLAUDE.md`](CLAUDE.md) before moving the arm.

```bash
# set HUE_BRIDGE_IP and ROBOT_IP to your own addresses first
python tools/hue.py pair                                   # press the Hue bridge's link button first
scp robot/servo_bridge.py ubuntu@ROBOT_IP:colony/servo_bridge.py
.venv/Scripts/python -u tools/sam_server.py                # keeps SAM 3.1 loaded
start_demo.bat                                             # opens http://127.0.0.1:8765
```

`start_demo.bat` uses the Python in `.venv`, or the one in `COLONY_PYTHON`. On the page, enter the agar height, press **Dry run**, then **Run demo**.

## Repository

| Path | Content |
|---|---|
| `tools/colony_agent.py`, `tools/test_colony_agent.py` | The critic loop and its test |
| `tools/offline_page.py`, `tools/offline_demo.py`, `evidence/offline_plate_*` | The offline demo and its saved plates |
| `tools/colony_detect.py`, `tools/sam_detect.py`, `tools/sam_server.py` | SAM 3.1 detection |
| `tools/colony_cycle.py`, `tools/colony_pick.py`, `tools/well_tour.py` | The full cycle, one pick, and the well moves |
| `tools/plate_rig.py`, `tools/a1lib.py`, `tools/well_reach.py`, `tools/rig_io.py` | Camera and plate geometry, arm model, safe moves, robot and camera access |
| `tools/demo_server.py`, `tools/demo_page.html` | The demo page for the rig |
| `robot/` | The bridge that runs on the robot, and the arm model |
| `docs/` | [Guides and write-ups](docs/README.md). `docs/history/` holds the working notes from the hackathon |
| `evidence/tip/` | Calibration and state files of this rig |

## What existed before the event

The robot's own control stack, [DOZorin](https://github.com/Porkchop911/DOZorin), existed before: servo and camera drivers, HTTP gateway, and the arm model and kinematics that are copied here unchanged (`robot/hwr.urdf`, `tools/hwr_kinematics.py`). So did an earlier needle prototype and a test plan, whose lessons are cited in comments. Everything else was built during the hackathon.

Open-source dependencies: [SAM 3.1](https://github.com/facebookresearch/sam3) (Meta), PyTorch, OpenCV, NumPy and the Philips Hue local API.
