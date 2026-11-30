# Crack model - plan, data and training

Goal: a small one-class (`crack`) detector that runs on the Raspberry Pi 5 and
whose boxes the GUI draws on the video. Boxes travel to the GUI as 0..1 fractions
(see INTERFACE.md section 4).

## Files
| File | Where | Purpose |
|---|---|---|
| `prepare_dataset.py` | `tools/` | merges datasets into one clean one-class YOLO dataset |
| `train_crack_detector.ipynb` | `training/` | Google Colab notebook: train, evaluate, export |

## 1. Collect data
Download in **YOLO format** (or YOLO segmentation - it is converted to boxes).
Check each licence and cite the datasets in the report.

| Dataset | Notes |
|---|---|
| DamSegment (Mendeley Data, University of Kansas, 2025) | concrete **dam** cracks and spalling; 1,500 detection images with YOLO / VOC boxes - best match - https://data.mendeley.com/datasets/z5z6gtt5t4/1 |
| Concrete400 | 379 building / pavement photos with masks and box files - https://www.ncbi.nlm.nih.gov/pmc/articles/PMC13634775/ |
| BanglaCrack-10 | building cracks, multi-class boxes, YOLOv8 release 640 x 640 - https://data.mendeley.com/datasets/wd8zjmgx4b/1 |
| Roboflow Universe "crack" projects | many, quality varies a lot - check labels before use |

SDNET2018 only labels small patches crack / no crack (no boxes), so it is not
suitable for training a detector.

**Your own underwater photos are the most valuable data.** Film a cracked concrete
slab or board in a tank with the real camera and lights: vary distance, light and
water clarity, a few hundred images. Keep them as a **test-only** set so you can
measure the real-world result.

## 2. Label your own images
Roboflow (free tier), CVAT or Label Studio. Tight boxes around visible cracks. For a
long diagonal crack use several boxes along it instead of one huge mostly-empty box.
Use the same rule on every image. Export as YOLO.

## 3. Build the dataset
First check which class id means crack (YOLO label files only hold numbers):
```bash
python tools/preview_labels.py --src "data/raw/DamSegment/Damage Detection" --n 12
```
Open `preview.png`: red = id 0, green = id 1, blue = id 2. In DamSegment id 0 is the
crack (thin dark lines) and id 1 is spalling (pits and holes). Then give the crack id
after `@`, and add crack-free images from the dataset's classification part with `--neg`
(a detector trained on almost only cracked images raises false alarms):
```bash
python tools/prepare_dataset.py \
    --src "damseg=data/raw/DamSegment/Damage Detection@0" \
    --neg "nocrack=data/raw/DamSegment/Classification/Non-Crack" --max-negative-ratio 0.3 \
    --out data/crack --underwater 0.5
```
Add `--dry-run` first. Further sources and the own-photos test set:

```bash
pip install opencv-python
python tools/prepare_dataset.py \
    --src damseg=data/raw/DamSegment \
    --src bangla=data/raw/BanglaCrack-10 \
    --src tank=data/raw/my_tank_images --test-only tank \
    --out data/crack --underwater 0.5
```
`--dry-run` first to see the statistics. The tool: maps every class to `crack`
(names with "no crack" become negative images, other defects are ignored), converts
polygons to boxes, splits train / val / test **without leakage** (Roboflow copies,
identical images and numbered shots of one scene stay together), keeps `--test-only`
sources out of training, and adds underwater-looking copies of a fraction of the
training images. Zip it (`python -c "import shutil; shutil.make_archive('data/crack_dataset','zip','data/crack')"`) and upload the zip to Google Drive as `My Drive > neptune > crack_dataset.zip`, the path the notebook expects.

## 4. Train (Colab)
Open `train_crack_detector.ipynb` in Google Colab, set the runtime to GPU, run the
cells. Start with `yolov9s.pt`; compare `yolov9t.pt`. `yolov9c.pt` is too heavy for
the Pi. Newer small Ultralytics models use identical commands and can be compared
the same way.

## 5. Evaluate
- precision, recall, mAP50 on the **test** set and on the **tank** set;
- open the prediction pictures: what is falsely boxed (joints, formwork, shadows),
  what is missed (thin, far, murky)?
- pick the confidence threshold (notebook section 5);
- add images of the failure cases and retrain. Repeat.

## 6. Run on the Pi
Export on the Pi (NCNN is the recommended format for its CPU) and measure speed:
```python
from ultralytics import YOLO
YOLO("best.pt").export(format="ncnn")
m = YOLO("best_ncnn_model")
r = m("test.jpg"); print(r[0].speed)      # ms per stage
```
YOLO does not have to run on every video frame: the GUI only needs boxes about
5 times per second. The Pi also runs SLAM and ROS 2, so measure the combined load.
Pick the model by recall on your underwater photos and frames per second on the Pi.

## 7. Connect to the system
The Pi bridge converts each box to `{"cls": "crack", "conf": c, "box": [x1,y1,x2,y2]}`
(0..1 fractions) and sends it in the `detections` message. To test a model on the
laptop first, set `USE_YOLO = True` and `MODEL_PATH` in `topside/main.py`.

## Keep out of Git
Add to `.gitignore`: `data/`, `runs/`, `*.pt`, `*.zip`, `*.onnx`. Put trained weights
in a GitHub Release (or Git LFS), not in normal commits.
